"""Executable implementation of Chapter 3 P0--P4, version e1-optimizer-1.

Two-dimensional Euclidean transitions, homogeneous co-located UAVs, private
chargers, constant powers/rates, zero fixed takeoff/landing costs.
No fixed teaching routes or precomputed performance gains are used.
"""
from __future__ import annotations
import argparse
from collections import Counter
from dataclasses import asdict, dataclass
from functools import lru_cache
import hashlib
import json
import math
from pathlib import Path
import random
import time

VERSION='e1-optimizer-1'
METHODS=('P0','P1','P2','P3','P4')
EPS=1e-9
Route=tuple[int,...]  # 2*strip_index + reverse_flag
Packages=tuple[Route,...]

@dataclass(frozen=True)
class Config:
    removal_min:float=0.1
    removal_max:float=0.3
    rho:float=0.2
    weight_min:float=0.1
    segment_length:int=50
    theta_start:float=0.05
    theta_end:float=0.001
    epsilon_T:float=0.02
    epsilon_Q:float=0.02
    final_reserve_fraction:float=0.1

@dataclass(frozen=True)
class RouteCost:
    F:float
    E:float
    C:float
    L:float
    sse:float

@dataclass(frozen=True)
class Schedule:
    T:float
    ends:tuple[float,...]
    sequences:tuple[tuple[Route,...],...]

@dataclass(frozen=True)
class Value:
    K:int
    L:float
    Q:float
    H:float
    T:float|None

class Deadline(Exception):pass
class NoSolution(ValueError):pass

def canonical(packages):return tuple(sorted(tuple(r) for r in packages if r))
def tolerant_le(a,b):return a<=b+EPS*max(1.,abs(b))

class Problem:
    def __init__(self,data):
        self.data=data;self.strips=data['strips'];self.M=len(self.strips);self.N=int(data['N'])
        if self.M<1 or self.N<1:raise NoSolution('nonempty strips and at least one UAV required')
        if len({s['id'] for s in self.strips})!=self.M:raise NoSolution('duplicate strip ids')
        m=data['model'];self.model=m
        self.vc=float(m['v_cov']);self.vt=float(m['v_tr'])
        self.pc=float(m['p_cov']);self.pt=float(m['p_tr']);self.rate=float(m['charge_rate']);self.cap=float(m['energy_max'])
        if any(not math.isfinite(x) or x<=0 for x in (self.vc,self.vt,self.pc,self.pt,self.rate,self.cap)):raise NoSolution('invalid positive model parameter')
        if m.get('t0',0)!=0 or m.get('e0',0)!=0:raise NoSolution('this implementation requires t0=e0=0')
        self.depot=tuple(map(float,data['depot']));self.mids=[];self.cover_t=[];self.cover_e=[];self.entry=[];self.exit=[]
        for s in self.strips:
            a=tuple(map(float,s['a']));b=tuple(map(float,s['b']))
            if len(a)!=2 or len(b)!=2 or not all(math.isfinite(z) for z in a+b):raise NoSolution('invalid endpoints')
            length=math.dist(a,b)
            if length<=0:raise NoSolution('zero strip length')
            self.cover_t.append(length/self.vc);self.cover_e.append(length/self.vc*self.pc)
            self.mids.append(((a[0]+b[0])/2,(a[1]+b[1])/2))
            self.entry.extend((a,b));self.exit.extend((b,a))
        self.out=tuple(math.dist(self.depot,a) for a in self.entry)
        self.back=tuple(math.dist(b,self.depot) for b in self.exit)
        self.edge=tuple(tuple(math.dist(b,a) for a in self.entry) for b in self.exit)
        rects=data.get('geometry',{}).get('rectangles')
        xx=([z for x,y,w,h in rects for z in (x,x+w)] if rects else [p[0] for s in self.strips for p in (s['a'],s['b'])])
        yy=([z for x,y,w,h in rects for z in (y,y+h)] if rects else [p[1] for s in self.strips for p in (s['a'],s['b'])])
        self.scale2=(max(xx)-min(xx))**2+(max(yy)-min(yy))**2
        if self.scale2<=0:raise NoSolution('zero spatial scale')
        self.route=lru_cache(maxsize=50000)(self._route)
        self._schedule_cache=lru_cache(maxsize=6000)(self._schedule)
        self.dispatch_requests=0
        self.lower_K=math.ceil(sum(self.cover_e)/self.cap-1e-12)
        for j in range(self.M):
            if not any(tolerant_le(self.route((2*j+r,)).E,self.cap) for r in (0,1)):
                raise NoSolution(f'atomic strip needs preprocessing: {self.strips[j]["id"]}')

    def _route(self,r:Route):
        if not r:return RouteCost(0.,0.,0.,0.,0.)
        L=self.out[r[0]]+sum(self.edge[a][b] for a,b in zip(r,r[1:]))+self.back[r[-1]]
        ct=sum(self.cover_t[v//2] for v in r);ce=sum(self.cover_e[v//2] for v in r)
        F=ct+L/self.vt;E=ce+L/self.vt*self.pt
        points=[self.mids[v//2] for v in r];mx=sum(p[0] for p in points)/len(r);my=sum(p[1] for p in points)/len(r)
        sse=sum((x-mx)**2+(y-my)**2 for x,y in points)
        return RouteCost(F,E,E/self.rate,L,sse)

    def _schedule(self,P:Packages):
        ends=[0.]*self.N;last_c=[0.]*self.N;seq=[[] for _ in range(self.N)]
        order=sorted(P,key=lambda r:(-(self.route(r).F+self.route(r).C),-self.route(r).C,r))
        for r in order:
            idx=max(range(self.N),key=lambda i:ends[i]);top=ends[idx]
            second=max((ends[i] for i in range(self.N) if i!=idx),default=0.)
            f=self.route(r).F
            choices=[]
            for i in range(self.N):
                after=ends[i]+last_c[i]+f
                choices.append((max(after,second if i==idx else top),after,i))
            _,after,i=min(choices);ends[i]=after;last_c[i]=self.route(r).C;seq[i].append(r)
        return Schedule(max(ends,default=0.),tuple(ends),tuple(tuple(s) for s in seq))

    def dispatch(self,P):
        self.dispatch_requests+=1
        return self._schedule_cache(P)

    def value(self,P,feedback=True):
        cc=[self.route(r) for r in P]
        return Value(len(P),sum(c.L for c in cc),sum(c.sse for c in cc)/(self.M*self.scale2),sum(c.E for c in cc),
                     self.dispatch(P).T if feedback else None)

    def validate(self,P):
        counts=Counter(v//2 for r in P for v in r)
        if counts!=Counter(range(self.M)):raise NoSolution('strip ownership is not exactly once')
        if not all(r and tolerant_le(self.route(r).E,self.cap) for r in P):raise NoSolution('energy violation')

    def initial(self):
        remaining=set(range(self.M));cursor=self.depot;order=[]
        while remaining:
            j=min(remaining,key=lambda j:(math.dist(cursor,self.mids[j]),j))
            order.append(j);remaining.remove(j);cursor=self.mids[j]
        packs=[];route=()
        for j in order:
            options=[route+(2*j+r,) for r in (0,1)]
            options=[r for r in options if tolerant_le(self.route(r).E,self.cap)]
            if not options:
                if route:packs.append(route)
                options=[(2*j+r,) for r in (0,1) if tolerant_le(self.route((2*j+r,)).E,self.cap)]
            if not options:raise NoSolution('greedy construction failed')
            route=min(options,key=lambda r:(self.route(r).L,r))
        if route:packs.append(route)
        P=canonical(packs);self.validate(P);return P

    def tail_order(self,schedule):
        seq=[];ends=[]
        for old in schedule.sequences:
            if not old:seq.append(());ends.append(0.);continue
            last=min(old,key=lambda r:(-self.route(r).C,r))
            new=tuple(r for r in old if r!=last)+(last,)
            seq.append(new)
            ends.append(sum(self.route(r).F for r in new)+sum(self.route(r).C for r in new[:-1]))
        result=Schedule(max(ends,default=0.),tuple(ends),tuple(seq))
        if not all(tolerant_le(b,a) for a,b in zip(schedule.ends,result.ends)):raise AssertionError('tail ordering increased time')
        return result

    def export(self,P,schedule,meta):
        uavs=[];pid=0
        for i,seq in enumerate(schedule.sequences,1):
            jobs=[]
            for r in seq:
                pid+=1;jobs.append({'id':f'P{pid:03d}',
                   'visits':[{'strip_id':self.strips[v//2]['id'],'reverse':bool(v%2)} for v in r]})
            uavs.append({'id':f'U{i}','sorties':jobs})
        val=self.value(P,False)
        return {'case_id':self.data['case_id'],'N':self.N,'depot':self.data['depot'],'model':self.model,
                'strips':self.strips,'uavs':uavs,'predicted':{'K':val.K,'T_max':schedule.T,'H':val.H},'optimizer':meta}


class Search:
    def __init__(self,problem,rng,config,start,deadline,feedback,scales):
        self.p=problem;self.rng=rng;self.cfg=config;self.start=start;self.deadline=deadline;self.feedback=feedback
        self.T0,self.Q0,self.H0,self.L0=scales
        self.attempts=0;self.complete=0;self.aborted=0;self.failed_repair=0;self.rejected_bounds=0;self.accepted=0
        self.dw=[1.]*3;self.rw=[1.]*2;self.dn=[0]*3;self.rn=[0]*2;self.dz=[0.]*3;self.rz=[0.]*2
        self.d_calls=[0]*3;self.r_calls=[0]*2;self.weight_updates=0;self.history=[]

    def check(self):
        if time.perf_counter()>=self.deadline:raise Deadline

    def destroy(self,P,op,q):
        if op==0:
            pool=self.rng.sample([v//2 for r in P for v in r],q)
        elif op==1:
            scores=[]
            for r in P:
                base=self.p.route(r).L
                for k,v in enumerate(r):
                    scores.append((-(base-self.p.route(r[:k]+r[k+1:]).L),v//2))
            pool=[j for _,j in sorted(scores)[:q]]
        else:
            pool=[]
            for r in sorted(P,key=lambda r:(len(r),r)):
                pool.extend(v//2 for v in r)
                if len(pool)>=q:break
        removed=set(pool)
        return canonical(tuple(v for v in r if v//2 not in removed) for r in P),pool

    def options(self,P,j,cap):
        self.check();base_T=self.p.dispatch(P).T if self.feedback else None
        best=[];scale=self.T0 if self.feedback else self.L0
        for ri in range(len(P)+1):
            new=ri==len(P)
            if new and len(P)>=cap:continue
            old=() if new else P[ri];old_L=self.p.route(old).L
            for pos in range(len(old)+1):
                for reverse in (0,1):
                    self.check();r=old[:pos]+(2*j+reverse,)+old[pos:];cost=self.p.route(r)
                    if not tolerant_le(cost.E,self.p.cap):continue
                    cand=canonical(P+(r,) if new else P[:ri]+(r,)+P[ri+1:])
                    dL=cost.L-old_L
                    delta=(self.p.dispatch(cand).T-base_T) if self.feedback else dL
                    key=(int(new),delta/scale,dL,ri,pos,reverse)
                    best.append((key,cand));best.sort(key=lambda z:z[0])
                    if len(best)>2:best.pop()
        return best

    def repair(self,P,pool,op,cap):
        pending=list(pool)
        while pending:
            self.check()
            if op==0:
                j=pending[0];opts=self.options(P,j,cap)
                if not opts:return None
            else:
                priorities=[]
                for j in pending:
                    opts=self.options(P,j,cap)
                    if not opts:return None
                    if len(opts)==1:priority=(1,0,0,-j)
                    else:
                        a,b=opts[0][0],opts[1][0];gap=b[0]-a[0]
                        priority=(0,gap,b[1]-a[1] if gap==0 else 0,-j)
                    priorities.append((priority,j,opts))
                _,j,opts=max(priorities,key=lambda x:x[0])
            P=opts[0][1];pending.remove(j)
        return P

    def objective(self,v,phase):
        if phase==1:return (v.T/self.T0) if self.feedback else v.L/self.L0
        if phase==2:return v.Q/self.Q0
        return v.H/self.H0

    def key(self,v,phase):
        if phase==1:return (v.K,v.T if self.feedback else v.L)
        if phase==2:return (v.Q,v.T,v.H)
        return (v.H,v.T,v.Q)

    def bounds(self,v,phase,fixed_K,Tbar,Qbar):
        if phase==1:return v.K<=fixed_K
        return v.K==fixed_K and tolerant_le(v.T,Tbar) and (phase!=3 or tolerant_le(v.Q,Qbar))

    def record(self,P,v,phase):
        self.history.append({'elapsed_s':time.perf_counter()-self.start,'phase':phase,**asdict(v),
                             'packages':[list(r) for r in P]})

    def run(self,P,phase,fixed_K,Tbar=math.inf,Qbar=math.inf):
        phase_start=time.perf_counter();span=max(self.deadline-phase_start,1e-12)
        current=best=P;cv=bv=self.p.value(P,self.feedback);self.record(best,bv,phase)
        complete_at_update=0
        while time.perf_counter()<self.deadline:
            d=self.rng.choices(range(3),weights=self.dw)[0];r=self.rng.choices(range(2),weights=self.rw)[0]
            self.attempts+=1;self.dn[d]+=1;self.rn[r]+=1;self.d_calls[d]+=1;self.r_calls[r]+=1
            q=self.rng.randint(max(1,math.ceil(self.cfg.removal_min*self.p.M)),max(1,math.ceil(self.cfg.removal_max*self.p.M)))
            try:
                partial,pool=self.destroy(current,d,q)
                candidate=self.repair(partial,pool,r,fixed_K)
                if candidate is None:self.failed_repair+=1;continue
                self.check();v=self.p.value(candidate,self.feedback)
            except Deadline:
                self.aborted+=1;break
            self.complete+=1;reward=0
            if self.bounds(v,phase,fixed_K,Tbar,Qbar):
                better_best=self.key(v,phase)<self.key(bv,phase)
                better_current=self.key(v,phase)<self.key(cv,phase)
                df=self.objective(v,phase)-self.objective(cv,phase)
                u=min(1.,max(0.,(time.perf_counter()-phase_start)/span))
                theta=self.cfg.theta_start*(self.cfg.theta_end/self.cfg.theta_start)**u
                accepted=(phase==1 and v.K<cv.K) or df<=0 or self.rng.random()<math.exp(-min(df/theta,745.))
                if accepted:current,cv=candidate,v;self.accepted+=1
                if better_best:
                    best,bv=candidate,v;reward=9;self.record(best,bv,phase)
                    if phase==1:fixed_K=bv.K
                elif accepted:reward=3 if better_current else 1
            else:self.rejected_bounds+=1
            self.dz[d]+=reward;self.rz[r]+=reward
            if self.complete-complete_at_update>=self.cfg.segment_length:
                for ww,nn,zz in ((self.dw,self.dn,self.dz),(self.rw,self.rn,self.rz)):
                    for a in range(len(ww)):
                        if nn[a]:ww[a]=max(self.cfg.weight_min,(1-self.cfg.rho)*ww[a]+self.cfg.rho*zz[a]/nn[a])
                        nn[a]=0;zz[a]=0.
                complete_at_update=self.complete;self.weight_updates+=1
        return best,bv

    def diagnostics(self):
        return {'attempts':self.attempts,'complete_candidates':self.complete,'aborted_by_deadline':self.aborted,
                'failed_repair':self.failed_repair,'rejected_bounds':self.rejected_bounds,'accepted':self.accepted,
                'destroy_calls':self.d_calls,'repair_calls':self.r_calls,'weight_updates':self.weight_updates,
                'final_destroy_weights':self.dw,'final_repair_weights':self.rw}


def solve(instance,method='P4',seed=0,budget_s=5.,config=None):
    if method not in METHODS:raise ValueError('method must be P0--P4')
    if budget_s<=0:raise ValueError('positive budget required')
    cfg=config or Config();start=time.perf_counter();p=Problem(instance);P=p.initial();p.validate(P)
    init=p.value(P,True);initial_hash=hashlib.sha256(repr(P).encode()).hexdigest()
    if time.perf_counter()-start>budget_s*(1-cfg.final_reserve_fraction):raise NoSolution('initialization exceeded search deadline')
    scales=(max(init.T,EPS),max(init.Q,EPS),max(init.H,EPS),max(init.L,EPS))
    histories=[];stages=[];refs={};rng=random.Random(seed)
    if method!='P0':
        search_begin=time.perf_counter();search_end=start+budget_s*(1-cfg.final_reserve_fraction)
        cuts=[search_end] if method!='P4' else [search_begin+(search_end-search_begin)*r for r in (.5,.75,1.)]
        best_K=init.K;Tbar=Qbar=math.inf
        for phase,end in enumerate(cuts,1):
            search=Search(p,rng,cfg,start,end,method!='P1',scales)
            P,val=search.run(P,phase,best_K,Tbar,Qbar)
            histories.extend(search.history)
            stages.append({'phase':phase,'end_value':asdict(val),**search.diagnostics()})
            if phase==1:
                best_K=val.K
                if method=='P4':
                    refs={'K_hat':val.K,'T_ref':val.T,'T_bar':(1+cfg.epsilon_T)*val.T};Tbar=refs['T_bar']
            elif phase==2:
                refs.update({'Q_ref':val.Q,'Q_bar':(1+cfg.epsilon_Q)*val.Q});Qbar=refs['Q_bar']
    p.validate(P);schedule=p.dispatch(P);pre_tail=schedule
    if method in ('P3','P4'):schedule=p.tail_order(schedule)
    if method=='P4':
        val=p.value(P,False)
        assert val.K==refs['K_hat'] and tolerant_le(schedule.T,refs['T_bar']) and tolerant_le(val.Q,refs['Q_bar'])
    elapsed=time.perf_counter()-start
    meta={'implementation_version':VERSION,'method':method,'seed':seed,'budget_s':budget_s,
          'solve_wall_s':elapsed,'budget_overrun':elapsed>budget_s,'config':asdict(cfg),'initial':asdict(init),
          'initial_hash':initial_hash,'K_lower_bound':p.lower_K,'stage_references':refs,
          'tail_before_T':pre_tail.T,'tail_after_T':schedule.T,'dispatch_requests_during_solve':p.dispatch_requests,
          'stage_stats':stages}
    meta['final']={**asdict(p.value(P,False)),'T':schedule.T}
    plan=p.export(P,schedule,meta)
    # Export overhead is counted too; independent SimPy replay is timed separately.
    meta['solve_wall_s']=time.perf_counter()-start;meta['budget_overrun']=meta['solve_wall_s']>budget_s
    diagnostics={'optimizer':meta,'convergence':histories,'package_routes':[list(r) for r in P]}
    return plan,diagnostics


if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--instance',type=Path,required=True);ap.add_argument('--method',choices=METHODS,default='P4')
    ap.add_argument('--seed',type=int,default=0);ap.add_argument('--budget',type=float,default=5.);ap.add_argument('--out',type=Path,required=True)
    args=ap.parse_args();data=json.loads(args.instance.read_text(encoding='utf-8-sig'))
    plan,diag=solve(data,args.method,args.seed,args.budget);args.out.mkdir(parents=True,exist_ok=True)
    (args.out/'plan.json').write_text(json.dumps(plan,ensure_ascii=False,indent=2),encoding='utf-8')
    (args.out/'search.json').write_text(json.dumps(diag,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps(plan['predicted']|{'solve_wall_s':plan['optimizer']['solve_wall_s']},ensure_ascii=False))
