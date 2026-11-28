from engine import run,recover,coverage_check,make_instance
from replay import replay
import json,math
from pathlib import Path
def test():
    cases=[]
    cfg={'N':4,'M':30,'shape':'L_shape','method':'P0','fault_count':0}
    base=run(cfg);plan=base['base']['plan'];events=base['base']['events'];T=base['base']['metrics']['T_max']
    for kind in ['outbound','cover','transfer','return','charge']:
        event=next(e for e in events if e['uav']=='U1' and e['event']==kind and e['end_s']>e['start_s'])
        tau=(event['start_s']+event['end_s'])/2
        for policy in ['R0','R1']:
            r=recover(plan,events,tau,['U1'],policy);assert r['metrics']['prefix_unchanged'] and r['metrics']['coverage_complete'];cases.append(f'{policy}_{kind}')
    for tau in [0,T*.8,T]:
        r=recover(plan,events,tau,['U1'],'R1');assert r['metrics']['energy_safe'];cases.append(f'boundary_{tau:.3f}')
    for n,k in [(2,1),(4,2),(6,3),(1,0)]:
        r=run({**cfg,'N':n,'fault_count':k,'fault_ratio':65,'policy':'R1'});assert not k or r['recovery']['metrics']['coverage_complete'];cases.append(f'fleet_{n}_fail_{k}')
    for shape in ['rectangle','multi_region']:
        r=run({**cfg,'shape':shape,'energy':'loose','fault_count':1,'fault_ratio':90,'policy':'R1'});assert r['recovery']['metrics']['healthy_return_complete'];cases.append('late_'+shape)
    try:run({**cfg,'N':2,'fault_count':2})
    except ValueError:cases.append('all_failed_rejected')
    else:raise AssertionError('all failed must be rejected')
    manual={'N':2,'depot':[0,-5],'model':{'v_cov':1.,'v_tr':2.,'p_cov':1.,'p_tr':.8,'charge_rate':1.,'energy_max':100.,'reserve':25.},'strips':[{'id':'short','a':[1,0],'b':[1,2]},{'id':'long','a':[2,0],'b':[2,12]}],
            'uavs':[{'id':'U1','sorties':[{'id':'A','visits':[{'strip_id':'short','reverse':False}]}]},{'id':'U2','sorties':[{'id':'B','visits':[{'strip_id':'long','reverse':False}]}]}]}
    bm,be=replay(manual);rr=recover(manual,be,10.,['U2'],'R0')
    wait=next(e for e in rr['events'] if e['uav']=='U1' and e['event']=='standby')
    charge=next(e for e in rr['events'] if e['uav']=='U1' and e['event']=='charge')
    assert math.isclose(wait['end_s'],10.) and math.isclose(charge['start_s'],10.)
    assert charge['battery_start']<125 and charge['battery_end']==125
    cases.append('idle_UAV_wait_and_charge_emitted_by_SimPy_not_retroactive')
    rr=run({**cfg,'N':8,'M':60,'shape':'multi_region','fault_count':7,'fault_ratio':80,'policy':'R1'})
    assert rr['recovery']['metrics']['coverage_complete'];cases.append('eight_UAVs_seven_failures')
    Path(__file__).with_name('engine_checks.json').write_text(json.dumps({'passed':len(cases),'checks':cases,'scope':'implementation checks for R0 and restricted tail-insertion R1, not thesis performance experiment'},ensure_ascii=False,indent=2),encoding='utf8')
    print(json.dumps({'passed':len(cases),'checks':cases},ensure_ascii=False,indent=2))
if __name__=='__main__':test()
