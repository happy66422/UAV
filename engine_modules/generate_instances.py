"""Freeze 48 matched instances before inspecting any method results."""
from pathlib import Path
import argparse
import hashlib
import json
import math
import random

ROOT=Path(__file__).resolve().parent

def base_geometry(shape,seed,M):
    h=20*(1+random.Random(seed).uniform(-.1,.1));strips=[];rects=[]
    if shape=='rectangle':rects=[(0,0,M,h)]
    elif shape=='L_shape':rects=[(0,0,M//2,h),(M//2,0,M-M//2,h/2)]
    elif shape=='multi_region':
        counts=[M//3+(i<M%3) for i in range(3)];x=0
        for n,ratio in zip(counts,(1,.75,.5)):
            rects.append((x,0,n,h*ratio));x+=n+5
    else:raise ValueError(shape)
    for x,y,w,height in rects:
        for j in range(w):strips.append({'id':f's{len(strips)+1:03d}','a':[x+j+.5,y],'b':[x+j+.5,y+height]})
    return h,strips,rects

def generate(folder):
    folder.mkdir(parents=True,exist_ok=True);manifest=[]
    for shape in ('rectangle','L_shape','multi_region'):
        for seed in (0,1):
            for M in (30,60):
                h,original,rects=base_geometry(shape,seed,M)
                cov=sum(math.dist(s['a'],s['b']) for s in original)
                for N in (3,4):
                    for energy in ('tight','loose'):
                        cap=cov/(9 if energy=='tight' else 4.5);depot=[0,-5]
                        strips=[];mapping={}
                        def split(s,depth=0):
                            a,b=s['a'],s['b'];E=math.dist(a,b)+.4*(math.dist(depot,a)+math.dist(b,depot))
                            if E<=cap+1e-9:
                                sid=f's{len(strips)+1:03d}';strips.append({'id':sid,'a':a,'b':b});return [sid]
                            if depth>=20:raise ValueError('atomic strip subdivision exhausted')
                            if max(.8*math.dist(depot,a),.8*math.dist(depot,b))>cap+1e-9:raise ValueError('unreachable endpoint')
                            mid=[(a[0]+b[0])/2,(a[1]+b[1])/2]
                            return split({'a':a,'b':mid},depth+1)+split({'a':mid,'b':b},depth+1)
                        for s in original:mapping[s['id']]=split(s)
                        cid=f'{shape}_g{seed}_M{M}_N{N}_{energy}'
                        data={'case_id':cid,'N':N,'depot':depot,'strips':strips,
                              'model':{'v_cov':1.,'v_tr':2.,'p_cov':1.,'p_tr':.8,'charge_rate':1.,'energy_max':cap,'reserve':.25*cap},
                              'geometry':{'shape':shape,'geometry_seed':seed,'nominal_M':M,'actual_M':len(strips),
                                          'height':h,'sweep_width':1.,'rectangles':rects,'energy_level':energy,
                                          'E_cov':cov,'reference_N':3,'subdivision_map':mapping,
                                          'coverage_construction':'vertical strips tile each rectangle at unit sweep width'}}
                        # Geometry coverage follows construction; audit segment lengths and child continuity.
                        assert abs(sum(math.dist(s['a'],s['b']) for s in strips)-cov)<1e-7
                        path=folder/f'{cid}.json';path.write_text(json.dumps(data,ensure_ascii=False,indent=2),encoding='utf-8')
                        manifest.append({'case_id':cid,'file':path.name,'sha256':hashlib.sha256(path.read_bytes()).hexdigest(),
                                         'shape':shape,'geometry_seed':seed,'nominal_M':M,'N':N,'energy':energy,'actual_M':len(strips)})
    # Deterministic selection made from the configuration order, before outcome data.
    pilot_indices=(0,7,12,19,24,31,36,47)
    (folder/'manifest.json').write_text(json.dumps({'schema_version':1,'count':len(manifest),
             'pilot_case_ids':[manifest[i]['case_id'] for i in pilot_indices],'instances':manifest},ensure_ascii=False,indent=2),encoding='utf-8')
    return manifest

if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--out',type=Path,default=ROOT/'instances');args=ap.parse_args()
    print('Generated',len(generate(args.out)),'instances in',args.out)
