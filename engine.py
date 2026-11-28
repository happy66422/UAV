"""Actual optimizer + SimPy replay + protected-prefix fault recovery.

Recovery policies implemented here are R0 and a restricted R1 (tail insertion).
They are not the proposed R2 ALNS or R3 boundary-migration research methods.
"""
from pathlib import Path
from copy import deepcopy
from collections import defaultdict
import sys,math,time,hashlib
ROOT=Path(__file__).resolve().parent;E1=ROOT.parent/'实验E1_SimPy'
if not E1.is_dir():E1=ROOT/'engine_modules'
sys.path.insert(0,str(E1))
from optimizer import solve,Problem,canonical
from replay import replay,compile_plan
import simpy
from generate_instances import base_geometry

TOL=1e-7
def make_instance(cfg):
    n=int(cfg.get('N',4));m=int(cfg.get('M',30));seed=int(cfg.get('seed',0));shape=cfg.get('shape','L_shape');energy=cfg.get('energy','tight')
    if not 1<=n<=8 or m not in (30,60) or shape not in ('rectangle','L_shape','multi_region') or energy not in ('tight','loose'):raise ValueError('场景参数超出支持范围')
    if not 0<=seed<=999:raise ValueError('种子应为0—999')
    h,strips,rects=base_geometry(shape,seed,m);cov=sum(math.dist(s['a'],s['b']) for s in strips);cap=cov/(9 if energy=='tight' else 4.5)
    return {'case_id':f'{shape}_g{seed}_M{m}_N{n}_{energy}','N':n,'depot':[0,-5],'strips':strips,'model':{'v_cov':1.,'v_tr':2.,'p_cov':1.,'p_tr':.8,'charge_rate':1.,'energy_max':cap,'reserve':.25*cap},'geometry':{'shape':shape,'rectangles':rects}}

def clip_events(events,until,uid=None):
    out=[]
    for e in events:
        if uid is not None and e['uav']!=uid:continue
        if e['start_s']>until+1e-9:continue
        if e['end_s']>e['start_s'] and e['start_s']>=until-1e-9:continue
        r=deepcopy(e)
        if r['end_s']>until:
            f=(until-r['start_s'])/(r['end_s']-r['start_s']);r['end_s']=until;r['battery_end']=r['battery_start']+(r['battery_end']-r['battery_start'])*f
            if r.get('a') is not None:r['b']=[a+(b-a)*f for a,b in zip(r['a'],r['b'])]
        out.append(r)
    return sorted(out,key=lambda e:(e['start_s'],e['end_s'],e['sortie'],e['event']))

def state_at(events,uid,t,plan):
    full=plan['model']['energy_max']+plan['model']['reserve'];pos=plan['depot'];b=full;active=None
    rows=sorted((e for e in events if e['uav']==uid),key=lambda e:(e['start_s'],e['end_s']))
    for e in rows:
        if e['start_s']>t:break
        f=1 if e['end_s']==e['start_s'] else min(1,max(0,(t-e['start_s'])/(e['end_s']-e['start_s'])))
        b=e['battery_start']+(e['battery_end']-e['battery_start'])*f
        pos=[a+(z-a)*f for a,z in zip(e['a'],e['b'])] if e.get('a') is not None else plan['depot']
        if f<1:active=e;break
    return {'uav':uid,'position':pos,'battery':b,'status':active['event'] if active else ('done' if rows and t>=max(e['end_s'] for e in rows) else 'idle'),'sortie':active['sortie'] if active else None,'frozen_until':active['end_s'] if active else t}

def route_cost(pkg,strips,model,depot):
    pos=depot;F=E=0.
    for v in pkg['visits']:
        s=strips[v['strip_id']];a,b=(s['b'],s['a']) if v.get('reverse',False) else (s['a'],s['b'])
        tr=math.dist(pos,a)/model['v_tr'];co=math.dist(a,b)/model['v_cov'];F+=tr+co;E+=tr*model['p_tr']+co*model['p_cov'];pos=b
    tr=math.dist(pos,depot)/model['v_tr'];return F+tr,E+tr*model['p_tr']

def schedule_value(uavs,strips,model,depot,offsets=None):
    ends=[];H=0.
    for u in uavs:
        times=[route_cost(p,strips,model,depot) for p in u['sorties']]
        if any(e>model['energy_max']+1e-7 for f,e in times):return None
        delay=(offsets or {}).get(u['id'],0) if any(p['id'].startswith('NEW') for p in u['sorties']) else 0
        ends.append(sum(f for f,e in times)+sum(e/model['charge_rate'] for f,e in times[:-1])+delay);H+=sum(e for f,e in times)
    return max(ends,default=0),H

def coverage_check(events,original):
    by=defaultdict(list)
    for e in events:
        if e['event']!='cover' or e['end_s']<=e['start_s']+1e-10:continue
        s=original[e.get('parent_id',e['strip_id'])];a=s['a'];vec=[b-a for a,b in zip(a,s['b'])];norm=sum(x*x for x in vec)
        u=sum((x-y)*z for x,y,z in zip(e['a'],a,vec))/norm;v=sum((x-y)*z for x,y,z in zip(e['b'],a,vec))/norm;by[s['id']].append(sorted((u,v)))
    for sid in original:
        parts=sorted(by[sid]);end=0.
        for a,b in parts:
            if abs(a-end)>1e-6:raise AssertionError(f'覆盖遗漏或重复: {sid} {a} {end}')
            end=b
        if abs(end-1)>1e-6:raise AssertionError(f'覆盖未完成: {sid}')
    return True

def replay_committed(data,tau):
    """SimPy emits the actual recovery ledger, including pre-recovery base wait.

    A finished healthy UAV does not retrospectively charge before the fault.
    The NEW marker is an execution eligibility gate, not a shifted timestamp.
    """
    pars,depot,strips,jobs=compile_plan(data);env=simpy.Environment();events=[]
    full=pars['energy_max']+pars['reserve']
    def process(uid,seq):
        battery=full
        def record(pid,kind,t0,b0,sid=None,a=None,b=None):
            events.append({'uav':uid,'sortie':pid,'event':kind,'start_s':t0,'end_s':env.now,'battery_start':b0,'battery_end':battery,'strip_id':sid,'a':a,'b':b})
        for k,job in enumerate(seq):
            if k==0 and job['id'].startswith('NEW') and env.now<tau:
                t0=env.now;yield env.timeout(tau-env.now);record('WAIT','standby',t0,battery,None,depot,depot)
            record(job['id'],'takeoff',env.now,battery)
            for leg in job['legs']:
                t0=env.now;b0=battery;yield env.timeout(leg['duration']);battery-=leg['energy']
                if battery<pars['reserve']-1e-7:raise AssertionError('恢复回放能量越界')
                record(job['id'],leg['kind'],t0,b0,leg['strip_id'],leg['a'],leg['b'])
            record(job['id'],'land',env.now,battery)
            if k+1<len(seq):
                if seq[k+1]['id'].startswith('NEW') and env.now<tau:
                    t0=env.now;yield env.timeout(tau-env.now);record('WAIT','standby',t0,battery,None,depot,depot)
                t0=env.now;b0=battery;yield env.timeout((full-battery)/pars['charge_rate']);battery=full;record(job['id'],'charge',t0,b0)
    env.run(until=env.all_of([env.process(process(uid,seq)) for uid,seq in jobs.items()]))
    return events

def recover(plan,base_events,tau,failed,policy='R1'):
    start=time.perf_counter();failed=set(failed);healthy=[u for u in plan['uavs'] if u['id'] not in failed]
    if not healthy:raise ValueError('没有健康无人机，无法完成故障接管')
    if not failed:return None
    original={s['id']:s for s in plan['strips']};model=plan['model'];depot=plan['depot'];snapshot=[state_at(base_events,u['id'],tau,plan) for u in plan['uavs']]
    residual=[];parents={};failed_prefix=[]
    for uid in sorted(failed):
        failed_prefix.extend(clip_events(base_events,tau,uid))
        for e in sorted((e for e in base_events if e['uav']==uid and e['event']=='cover'),key=lambda e:e['start_s']):
            if e['end_s']<=tau+1e-9:continue
            f=max(0,(tau-e['start_s'])/(e['end_s']-e['start_s']));a=[x+(y-x)*f for x,y in zip(e['a'],e['b'])]
            sid=f'R{len(residual)+1:03}';residual.append({'id':sid,'a':a,'b':list(e['b'])});parents[sid]=e['strip_id']
    rec=deepcopy(plan);rec.pop('predicted',None);rec.pop('optimizer',None);rec['uavs']=deepcopy(healthy);rec['N']=len(healthy)
    owned={v['strip_id'] for u in healthy for pkg in u['sorties'] for v in pkg['visits']}
    rec['strips']=[deepcopy(original[x]) for x in original if x in owned]+residual
    strips={s['id']:s for s in rec['strips']};inserted=0;remaining=[]
    original_ends={u['id']:max((e['end_s'] for e in base_events if e['uav']==u['id'] and e['event']=='land'),default=0) for u in healthy}
    offsets={uid:max(0,tau-end) for uid,end in original_ends.items()}
    timing={}
    for e in base_events:
        k=(e['uav'],e['sortie']);v=timing.setdefault(k,{'takeoff':math.inf,'last_cover':-math.inf})
        if e['event']=='takeoff':v['takeoff']=e['start_s']
        if e['event']=='cover':v['last_cover']=max(v['last_cover'],e['end_s'])
    for task in residual:
        best=None
        if policy=='R1':
            for i,u in enumerate(rec['uavs']):
                for j,pkg in enumerate(u['sorties']):
                    window=timing.get((u['id'],pkg['id']))
                    # Original visits are immutable. Tail insertion is legal only
                    # before the original return has begun, or in a future sortie.
                    if not window or window['last_cover']<=tau+1e-9:continue
                    for rev in [False,True]:
                        candidate=deepcopy(rec['uavs']);candidate[i]['sorties'][j]['visits'].append({'strip_id':task['id'],'reverse':rev})
                        val=schedule_value(candidate,strips,model,depot,offsets)
                        if val is None:continue
                        key=(*val,i,j,rev)
                        if best is None or key<best[0]:best=(key,candidate)
        if best:rec['uavs']=best[1];inserted+=1
        else:remaining.append(task)
    new_count=0
    if remaining:
        sub={'N':len(healthy),'depot':depot,'model':model,'strips':remaining}
        problem=Problem(sub);packages=problem.initial();problem.validate(packages)
        for route in packages:
            new_count+=1;pkg={'id':f'NEW{new_count:03}','visits':[{'strip_id':remaining[v//2]['id'],'reverse':bool(v%2)} for v in route]}
            candidates=[]
            for i,u in enumerate(rec['uavs']):
                candidate=deepcopy(rec['uavs']);candidate[i]['sorties'].append(pkg);val=schedule_value(candidate,strips,model,depot,offsets)
                assert val is not None;candidates.append(((*val,i),candidate))
            # All original task packages may have ended before tau. New work
            # must not be scheduled retrospectively; readiness is handled below.
            rec['uavs']=min(candidates,key=lambda x:x[0])[1]
    events=replay_committed(rec,tau)
    predicted=schedule_value(rec['uavs'],strips,model,depot,offsets)
    actual=max((e['end_s'] for e in events),default=0)
    if not math.isclose(actual,predicted[0],rel_tol=1e-9,abs_tol=1e-7):raise AssertionError('恢复SimPy时序与独立代数复算不一致')
    # Verify the protected current segment, including remaining coverage and charge.
    for state in snapshot:
        uid=state['uav']
        if uid in failed:continue
        freeze=max(tau,state['frozen_until'])
        before=clip_events(base_events,freeze,uid);after=clip_events(events,freeze,uid)
        # Compare positive-duration prefix segments; zero-time boundary markers
        # do not prescribe the next segment beginning exactly at the edit boundary.
        before=[e for e in before if e['end_s']>e['start_s']+1e-9 and e['event']!='standby'];after=[e for e in after if e['end_s']>e['start_s']+1e-9 and e['event']!='standby']
        if len(before)!=len(after):raise AssertionError(f'冻结前缀段数改变: {uid}')
        for a,b in zip(before,after):
            for key in ['event','sortie','strip_id']:
                if a[key]!=b[key]:raise AssertionError(f'冻结任务改变: {uid}')
            for key in ['start_s','end_s','battery_start','battery_end']:
                if not math.isclose(a[key],b[key],rel_tol=1e-9,abs_tol=1e-7):raise AssertionError(f'冻结状态改变: {uid} {key}')
        actual_state=state_at(events,uid,tau,plan)
        if abs(actual_state['battery']-state['battery'])>1e-7 or math.dist(actual_state['position'],state['position'])>1e-7:raise AssertionError(f'故障快照继承错误: {uid}')
    for e in events:
        if e['strip_id'] in parents:e['parent_id']=parents[e['strip_id']]
        e['recovery']=str(e['sortie']).startswith('NEW') or e['strip_id'] in parents
    combined=failed_prefix+events
    for uid in failed:
        st=next(x for x in snapshot if x['uav']==uid);combined.append({'uav':uid,'sortie':'FAULT','event':'fault','start_s':tau,'end_s':tau,'battery_start':st['battery'],'battery_end':st['battery'],'strip_id':None,'a':st['position'],'b':st['position']})
    coverage_check(combined,original)
    for e in events:
        if e['battery_end']<model['reserve']-1e-7:raise AssertionError('健康机能量违反')
    # Original healthy task ownership, directions and relative order are protected.
    for u in healthy:
        v=next(x for x in rec['uavs'] if x['id']==u['id'])
        for pkg in u['sorties']:
            new=next(x for x in v['sorties'] if x['id']==pkg['id'])
            assert [x for x in new['visits'] if x['strip_id'] in original]==pkg['visits']
    end=max((e['end_s'] for e in events if e['event']=='land'),default=tau)
    H=sum(e['battery_start']-e['battery_end'] for e in combined if e['event'] in ('outbound','cover','transfer','return'))
    return {'plan':rec,'events':sorted(combined,key=lambda e:(e['start_s'],e['end_s'])),'snapshot':snapshot,'residual':residual,'parents':parents,'metrics':{'T_max':max(tau,end),'H':H,'new_sorties':new_count,'inserted_tasks':inserted,'residual_tasks':len(residual),'wall_s':time.perf_counter()-start,'coverage_complete':True,'energy_safe':True,'prefix_unchanged':True,'healthy_return_complete':True,'analytic_match':True},'policy':policy,'failed':sorted(failed),'tau':tau,'plan_version':2}

def run(cfg):
    data=make_instance(cfg);method=cfg.get('method','P4');budget=float(cfg.get('budget',3));seed=int(cfg.get('seed',0));k=int(cfg.get('fault_count',0))
    if method not in ('P0','P1','P2','P3','P4') or not 1<=budget<=15:raise ValueError('方法或计算预算无效')
    if not 0<=k<data['N']:raise ValueError('故障机数必须小于机群总数，至少保留一架健康机')
    begin=time.perf_counter();plan,diag=solve(data,method,seed,budget);wall=time.perf_counter()-begin;sim,events=replay(plan)
    if sim['status']!='feasible' or not sim['analytic_match'] or not all(sim.get('prediction_match',{}).values()):raise AssertionError('初始计划回放失败')
    source_hashes={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in [Path(__file__),Path(sys.modules['optimizer'].__file__),Path(sys.modules['replay'].__file__)]}
    out={'config':cfg,'instance':data,'versions':{'platform':'V3','initial_optimizer':'e1-optimizer-1','recovery':'R0/R1-tail-insertion-v1','source_sha256':source_hashes},'base':{'plan':plan,'events':events,'metrics':sim,'solve_wall_s':wall,'budget_overrun':wall>budget},'recovery':None,'notes':['故障恢复使用快照重建及第二次SimPy回放；仿真时钟同步提交，计算耗时单独报告。','R1仅实现合法尾部插入和新增回退架次，尚未实现第四章R2自适应搜索与R3尾段迁移。']}
    if k:
        ratio=float(cfg.get('fault_ratio',35))/100
        if not 0<=ratio<=1:raise ValueError('故障时刻比例应为0—100%')
        failed=cfg.get('failed_ids') or [u['id'] for u in plan['uavs'][:k]]
        if len(set(failed))!=k or not set(failed)<={u['id'] for u in plan['uavs']}:raise ValueError('故障无人机选择与数量不一致')
        policy=cfg.get('policy','R1')
        if policy not in ('R0','R1'):raise ValueError('当前仅接入R0与受限R1恢复策略')
        out['recovery']=recover(plan,events,sim['T_max']*ratio,failed,policy)
    return out
