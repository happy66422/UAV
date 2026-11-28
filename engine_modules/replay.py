"""Deterministic segment-level replay, not an ALNS optimizer or flight controller.

python replay.py --self-check
python replay.py --plan pilot_plan.json --out results/external
"""
from __future__ import annotations
import argparse
from collections import Counter
from copy import deepcopy
import csv
import json
import math
from pathlib import Path
import sys
import time

ROOT=Path(__file__).resolve().parent
if (ROOT/'.deps').exists():sys.path.insert(0,str(ROOT/'.deps'))
import simpy

TOL=1e-9
class InvalidPlan(ValueError):pass

def close(a,b):return math.isclose(a,b,rel_tol=TOL,abs_tol=TOL)
def positive(v,name,allow_zero=False):
    if not isinstance(v,(int,float)) or isinstance(v,bool) or not math.isfinite(v):raise InvalidPlan(f'non-finite {name}')
    if v<0 or (not allow_zero and v==0):raise InvalidPlan(f'invalid {name}')
    return float(v)
def point(v):
    if not isinstance(v,(list,tuple)) or len(v)!=2:raise InvalidPlan('point must have two coordinates')
    if not all(isinstance(x,(int,float)) and not isinstance(x,bool) and math.isfinite(x) for x in v):raise InvalidPlan('non-finite coordinate')
    return tuple(float(x) for x in v)
def distance(a,b):return math.hypot(a[0]-b[0],a[1]-b[1])

def compile_plan(data):
    """Rebuild segment geometry. Do not read optimizer F/E/C summaries."""
    m=data['model'];depot=point(data['depot'])
    pars={k:positive(m[k],k) for k in ['v_cov','v_tr','p_cov','p_tr','charge_rate','energy_max']}
    pars['reserve']=positive(m.get('reserve',0),'reserve',True)
    strips={}
    for s in data['strips']:
        if s['id'] in strips:raise InvalidPlan('duplicate strip id')
        a,b=point(s['a']),point(s['b'])
        if distance(a,b)==0:raise InvalidPlan('zero-length strip')
        strips[s['id']]=(a,b)
    if len(data['uavs'])!=data['N'] or data['N']<1:raise InvalidPlan('N does not match UAV records')
    seen_u=set();seen_p=set();counts=Counter();jobs={}
    for u in data['uavs']:
        uid=u['id']
        if uid in seen_u:raise InvalidPlan('duplicate UAV id')
        seen_u.add(uid);jobs[uid]=[]
        for sortie in u['sorties']:
            pid=sortie['id']
            if pid in seen_p:raise InvalidPlan('duplicate sortie id')
            seen_p.add(pid)
            if not sortie['visits']:raise InvalidPlan('empty sortie')
            legs=[];pos=depot
            def add_leg(kind,a,b,strip_id=None):
                cov=kind=='cover';dur=distance(a,b)/pars['v_cov' if cov else 'v_tr']
                power=pars['p_cov' if cov else 'p_tr']
                legs.append({'kind':kind,'a':a,'b':b,'strip_id':strip_id,'duration':dur,'energy':dur*power})
            for j,v in enumerate(sortie['visits']):
                sid=v['strip_id']
                if sid not in strips:raise InvalidPlan('unknown strip id')
                if not isinstance(v.get('reverse',False),bool):raise InvalidPlan('reverse must be boolean')
                a,b=strips[sid]
                if v.get('reverse',False):a,b=b,a
                add_leg('outbound' if j==0 else 'transfer',pos,a)
                add_leg('cover',a,b,sid);counts[sid]+=1;pos=b
            add_leg('return',pos,depot)
            e=sum(x['energy'] for x in legs)
            if e>pars['energy_max'] and not close(e,pars['energy_max']):raise InvalidPlan(f'energy limit: {pid}')
            jobs[uid].append({'id':pid,'legs':legs})
    if any(counts[sid]!=1 for sid in strips) or len(counts)!=len(strips):raise InvalidPlan('coverage missing or duplicated')
    return pars,depot,strips,jobs

def analytic_reference(data):
    """Separate algebraic code path from raw visits; used only for consistency."""
    m=data['model'];ss={s['id']:(point(s['a']),point(s['b'])) for s in data['strips']}
    depot=point(data['depot']);ends={};total=0;flight_count=0;charges=0
    for u in data['uavs']:
        now=0
        for k,r in enumerate(u['sorties']):
            cursor=depot;flight=0;energy=0
            for visit in r['visits']:
                entry,exit=ss[visit['strip_id']]
                if visit.get('reverse',False):entry,exit=exit,entry
                tr=math.hypot(cursor[0]-entry[0],cursor[1]-entry[1])/m['v_tr']
                co=math.hypot(entry[0]-exit[0],entry[1]-exit[1])/m['v_cov']
                flight+=tr+co;energy+=tr*m['p_tr']+co*m['p_cov'];cursor=exit
            tr=math.hypot(cursor[0]-depot[0],cursor[1]-depot[1])/m['v_tr']
            flight+=tr;energy+=tr*m['p_tr'];now+=flight;total+=energy;flight_count+=1
            if k<len(u['sorties'])-1:now+=energy/m['charge_rate'];charges+=1
        ends[u['id']]=now
    return {'T_i':ends,'T_max':max(ends.values(),default=0),'H':total,'K':flight_count,'charge_count':charges}

def replay(data):
    start=time.perf_counter()
    try:pars,depot,strips,jobs=compile_plan(data)
    except (InvalidPlan,KeyError,TypeError) as exc:
        return {'status':'invalid_plan','reason':str(exc),'simpy_version':simpy.__version__,'sim_wall_s':time.perf_counter()-start},[]
    env=simpy.Environment();events=[];finish={};covered=Counter();k_count=0;total_energy=0;charge_count=0
    full=pars['energy_max']+pars['reserve'];battery_floor=full
    # One private charger per UAV; no artificial shared charging queue.
    chargers={uid:simpy.Resource(env,capacity=1) for uid in jobs}
    def record(uid,pid,kind,t0,t1,b0,b1,strip_id=None,a=None,b=None):
        events.append({'uav':uid,'sortie':pid,'event':kind,'start_s':t0,'end_s':t1,
                       'battery_start':b0,'battery_end':b1,'strip_id':strip_id,
                       'a':a,'b':b})
    def uav_process(uid,seq):
        nonlocal k_count,total_energy,charge_count,battery_floor
        battery=full;position=depot
        for index,r in enumerate(seq):
            assert position==depot and close(battery,full)
            need=sum(x['energy'] for x in r['legs'])
            assert need<=battery-pars['reserve'] or close(need,battery-pars['reserve'])
            k_count+=1;record(uid,r['id'],'takeoff',env.now,env.now,battery,battery)
            for leg in r['legs']:
                assert position==leg['a']
                before=battery;t0=env.now
                yield env.timeout(leg['duration'])
                battery-=leg['energy'];total_energy+=leg['energy'];position=leg['b']
                assert battery>=pars['reserve'] or close(battery,pars['reserve'])
                battery_floor=min(battery_floor,battery)
                if leg['kind']=='cover':covered[leg['strip_id']]+=1
                record(uid,r['id'],leg['kind'],t0,env.now,before,battery,leg['strip_id'],leg['a'],leg['b'])
            assert position==depot
            record(uid,r['id'],'land',env.now,env.now,battery,battery)
            if index+1<len(seq):
                arrival=env.now
                with chargers[uid].request() as req:
                    yield req
                    assert close(env.now,arrival)
                    before=battery;t0=env.now
                    yield env.timeout((full-battery)/pars['charge_rate'])
                    battery=full;charge_count+=1
                    record(uid,r['id'],'charge',t0,env.now,before,battery)
        finish[uid]=env.now
    procs=[env.process(uav_process(uid,seq)) for uid,seq in jobs.items()]
    env.run(until=env.all_of(procs))
    ref=analytic_reference(data)
    okay=(k_count==ref['K'] and charge_count==ref['charge_count'] and close(env.now,ref['T_max'])
          and close(total_energy,ref['H']) and all(close(finish[u],ref['T_i'][u]) for u in finish))
    metrics={'status':'feasible','K':k_count,'T_max':env.now,'T_i':finish,'H':total_energy,
             'charge_count':charge_count,'battery_min':battery_floor,
             'coverage_complete':all(covered[s]==1 for s in strips),'return_complete':True,
             'analytic_match':okay,'reference':ref,'simpy_version':simpy.__version__,
             'time_unit':'s','energy_unit':'normalized','sim_wall_s':time.perf_counter()-start}
    assert okay and metrics['coverage_complete']
    # Predictions are never used to drive the simulation clock.
    if 'predicted' in data:
        metrics['prediction_match']={k:close(float(v),metrics[k]) for k,v in data['predicted'].items() if k in ('K','T_max','H')}
    return metrics,events

def pilot_plan():
    strips=[{'id':f's{x}','a':[x,0],'b':[x,4]} for x in range(1,7)]
    us=[]
    for i in range(1,4):
        us.append({'id':f'U{i}','sorties':[{'id':f'P{x}','visits':[{'strip_id':f's{x}','reverse':False}]} for x in (i+3,i)]})
    return {'case_id':'constructed_three_uav_six_strip','N':3,'depot':[0,0],
            'model':{'v_cov':1,'v_tr':2,'p_cov':1,'p_tr':0.8,'energy_max':10,'reserve':5,'charge_rate':1},
            'strips':strips,'uavs':us}

def save_run(folder,data,metrics,events):
    folder.mkdir(parents=True,exist_ok=True)
    (folder/'plan.json').write_text(json.dumps(data,ensure_ascii=False,indent=2),encoding='utf-8')
    (folder/'metrics.json').write_text(json.dumps(metrics,ensure_ascii=False,indent=2),encoding='utf-8')
    if events:
        with (folder/'events.csv').open('w',encoding='utf-8-sig',newline='') as f:
            writer=csv.DictWriter(f,fieldnames=list(events[0]));writer.writeheader();writer.writerows(events)

def self_check(out):
    p=pilot_plan();m,e=replay(p);save_run(out/'pilot_before',p,m,e)
    # Closed form for U3: two strip paths at x=6 and x=3, with charge only after x=6.
    f6=4+(6+math.sqrt(52))/2;f3=8;e6=4+0.4*(6+math.sqrt(52));e3=7.2
    assert close(m['T_max'],f6+e6+f3)
    p2=deepcopy(p)
    for u in p2['uavs']:u['sorties'].reverse()
    m2,e2=replay(p2);save_run(out/'pilot_after_tail_order',p2,m2,e2)
    assert close(m2['T_max'],f3+e3+f6)
    assert m2['T_max']<=m['T_max'] and m2['K']==m['K'] and close(m2['H'],m['H'])
    checks=[{'test':'three_uav_segment_replay_and_closed_form','passed':True},
            {'test':'fixed_package_tail_order','passed':True}]
    single=deepcopy(p);single['N']=1;single['strips']=single['strips'][:1];single['uavs']=single['uavs'][:1]
    single['uavs'][0]['sorties']=[{'id':'one','visits':[{'strip_id':'s1'}]}]
    one,ee=replay(single);assert one['charge_count']==0 and not any(x['event']=='charge' for x in ee)
    checks.append({'test':'no_final_recharge','passed':True})
    idle=deepcopy(p);idle['N']=4;idle['uavs'].append({'id':'U4','sorties':[]})
    mi,_=replay(idle);assert mi['T_i']['U4']==0 and close(mi['T_max'],m['T_max'])
    checks.append({'test':'idle_uav','passed':True})
    duplicate=deepcopy(p);duplicate['model']['energy_max']=100
    duplicate['uavs'][0]['sorties'][0]['visits'].append({'strip_id':'s1'})
    assert replay(duplicate)[0]['reason']=='coverage missing or duplicated'
    missing=deepcopy(p);missing['uavs'][0]['sorties'].pop()
    assert replay(missing)[0]['status']=='invalid_plan'
    checks.append({'test':'missing_and_duplicate_rejected','passed':True})
    over=deepcopy(p);over['model']['energy_max']=6
    assert replay(over)[0]['status']=='invalid_plan'
    checks.append({'test':'over_energy_rejected','passed':True})
    edge=deepcopy(single);edge['model']['energy_max']=analytic_reference(edge)['H']
    assert replay(edge)[0]['status']=='feasible'
    checks.append({'test':'energy_equality_boundary','passed':True})
    forged=deepcopy(p);forged['predicted']={'T_max':1.0}
    assert not replay(forged)[0]['prediction_match']['T_max']
    checks.append({'test':'untrusted_prediction_detected','passed':True})
    summary={'scope':'constructed correctness cases, not ALNS performance results','simpy_version':simpy.__version__,
             'checks':checks,'before':m,'after_tail_order':m2}
    out.mkdir(parents=True,exist_ok=True)
    (out/'self_check.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding='utf-8')
    (ROOT/'pilot_plan.json').write_text(json.dumps(p,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps({'checks_passed':len(checks),'before_Tmax':m['T_max'],'after_Tmax':m2['T_max'],
                      'K':m['K'],'H':m['H'],'charge_count':m['charge_count']},ensure_ascii=False,indent=2))

if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--self-check',action='store_true');ap.add_argument('--plan',type=Path)
    ap.add_argument('--out',type=Path,default=ROOT/'results');args=ap.parse_args()
    if args.self_check:self_check(args.out)
    elif args.plan:
        data=json.loads(args.plan.read_text(encoding='utf-8-sig'));metrics,events=replay(data)
        save_run(args.out,data,metrics,events);print(json.dumps(metrics,ensure_ascii=False,indent=2))
    else:ap.error('use --self-check or --plan FILE')
