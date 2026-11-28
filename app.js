'use strict';
const $=id=>document.getElementById(id),colors=['#4f72dc','#e6a142','#25a584','#9570cf','#dd6e90','#299bb4','#aa8344','#7d8b9c'];
const names={outbound:'转场出发',cover:'覆盖作业',transfer:'条带转场',return:'返航',charge:'回充',takeoff:'起飞',land:'降落',fault:'故障退出',done:'任务结束',idle:'待命',standby:'基站待命'};
const shapeNames={rectangle:'矩形区域',L_shape:'L形区域',multi_region:'多区域'};
let result=null,t=0,playing=false,last=0,committed=false,view='scenario',faultShown=false,working=false;
function choices(){const n=Math.max(1,Math.min(8,+$('N').value||1));$('fault-count').max=n-1;$('fault-count').value=Math.min(+$('fault-count').value,n-1);const k=+$('fault-count').value;
  const previous=new Set([...$('uav-choices').querySelectorAll('input:checked')].map(e=>e.value));$('uav-choices').innerHTML=Array.from({length:n},(_,i)=>`<label><input type="checkbox" value="U${i+1}" ${previous.size?previous.has('U'+(i+1))?'checked':'':i<k?'checked':''}> U${i+1}</label>`).join('');
  let boxes=[...$('uav-choices').querySelectorAll('input')];if(boxes.filter(x=>x.checked).length!==k)boxes.forEach((x,i)=>x.checked=i<k);
  boxes.forEach(x=>x.onchange=()=>{let c=boxes.filter(b=>b.checked).length;if(c>=n){x.checked=false;showError('至少需要保留一架健康无人机。');return;}$('fault-count').value=c;$('extension').hidden=c<=1;});$('extension').hidden=k<=1;
}
$('N').onchange=choices;$('fault-count').onchange=()=>{$('uav-choices').innerHTML='';choices()};$('chapter').onchange=()=>{$('fault-settings').hidden=$('chapter').value==='3'};$('fault-ratio').oninput=()=>{$('ratio-value').textContent=`原计划进度 ${$('fault-ratio').value}%`};choices();
function showError(text){$('error').textContent=text;$('error').hidden=false}
function hasFault(){return !!result?.recovery}
function inScenario(){return view==='scenario'&&hasFault()}
function active(){return inScenario()&&committed?result.recovery:result.base}
function duration(){return inScenario()?result.recovery.metrics.T_max:result.base.metrics.T_max}
function uidColor(uid){return colors[(+uid.slice(1)-1)%colors.length]}
function number(v){return Number(v).toFixed(2)}
async function generate(e){if(e)e.preventDefault();if(working)return;playing=false;$('play').textContent='播放';working=true;$('generate').disabled=true;$('error').hidden=true;$('job-status').textContent='正在运行优化器、SimPy与故障恢复校验…';$('connection').textContent='计算中';
  const cfg={N:+$('N').value,M:+$('M').value,shape:$('shape').value,energy:$('energy').value,method:$('method').value,budget:+$('budget').value,seed:+$('seed').value,fault_count:$('chapter').value==='4'?+$('fault-count').value:0,fault_ratio:+$('fault-ratio').value,policy:$('policy').value,failed_ids:[...$('uav-choices').querySelectorAll('input:checked')].map(x=>x.value)};
  if(!cfg.fault_count)cfg.failed_ids=[];
  try{const response=await fetch('/api/simulate',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(cfg)});const data=await response.json();if(!response.ok)throw Error(data.error||'计算失败');result=data;t=0;committed=false;faultShown=false;view='scenario';$('freeze-panel').hidden=true;$('map-empty').hidden=true;
    const base=data.base.metrics,rec=data.recovery?.metrics;$('base-time').textContent=number(base.T_max)+' s';$('base-sorties').textContent=`总起飞 ${base.K} 架次 · 求解 ${number(data.base.solve_wall_s)} s`;$('recovery-time').textContent=rec?number(rec.T_max)+' s':'无故障';$('delay').textContent=rec?`相对原计划 ${rec.T_max>=base.T_max?'+':''}${number(rec.T_max-base.T_max)} s`:'完整覆盖后返航';$('new-sorties').textContent=rec?rec.new_sorties:0;$('inserted').textContent=rec?`既有架次插入 ${rec.inserted_tasks} 个残余任务`:'无需接管';$('validation').textContent='全部通过';
    $('run-title').textContent=`${shapeNames[cfg.shape]} · ${cfg.N}架无人机 · ${cfg.M}条带 · ${cfg.energy==='tight'?'紧':'松'}能量 · ${cfg.method}`;$('scene-meta').textContent=hasFault()?`故障 ${data.recovery.failed.join('、')} · ${cfg.policy}恢复策略`:'完整覆盖与独立回充';$('job-status').textContent=`已生成真实计划，运行编号 ${data.run_id}`;$('connection').textContent='本地引擎已连接';
    if(data.base.budget_overrun)showError(`本次初始求解耗时${number(data.base.solve_wall_s)} s，超过预算${cfg.budget} s，结果可回放但不计作预算达标。`);
    $('scope').textContent=hasFault()?(cfg.fault_count>1?'多机同时故障为扩展演示；':'单机永久退出；')+'R1仅为尾部容量插入，尚非完整R2/R3。':'P0—P4由原优化器重新求解，执行由SimPy记录。';
    for(const id of ['play','restart','seek','export'])$(id).disabled=false;draw();
  }catch(error){showError(error.message);$('job-status').textContent='本次计算未提交。请检查参数或错误信息。';$('connection').textContent='计算未完成';}finally{working=false;$('generate').disabled=false;}
}
$('settings').onsubmit=generate;
function stateAt(uid,events){const full=result.instance.model.energy_max+result.instance.model.reserve,depot=result.instance.depot;let p=depot,battery=full,status='待命',sortie=null;const rows=events.filter(e=>e.uav===uid).sort((a,b)=>a.start_s-b.start_s||a.end_s-b.end_s);
  for(const e of rows){if(e.start_s>t+1e-8)break;let f=e.end_s===e.start_s?1:Math.min(1,Math.max(0,(t-e.start_s)/(e.end_s-e.start_s)));battery=e.battery_start+(e.battery_end-e.battery_start)*f;sortie=e.sortie;status=names[e.event]||e.event;if(e.a)p=e.a.map((v,j)=>v+(e.b[j]-v)*f);else p=depot;if(f<1)break;}
  const failed=inScenario()&&t>=result.recovery.tau-1e-7&&result.recovery.failed.includes(uid);
  if(failed){const s=result.recovery.snapshot.find(s=>s.uav===uid);p=s.position;battery=s.battery;status='故障退出'}
  else if(rows.length&&t>=Math.max(...rows.map(e=>e.end_s))-1e-7)status='任务结束';else if(inScenario()&&!committed&&faultShown)status+=' · 前缀锁定';
  return{uid,p,battery,status,sortie,failed};
}
function surface(id){const el=$(id),r=el.getBoundingClientRect(),dpr=devicePixelRatio||1;el.width=Math.round(r.width*dpr);el.height=Math.round(r.height*dpr);const c=el.getContext('2d');c.scale(dpr,dpr);c.font='11px "Segoe UI","Microsoft YaHei",sans-serif';return[c,r.width,r.height]}
function draw(){if(!result)return;const events=active().events,inst=result.instance,horizon=duration();const states=result.base.plan.uavs.map(u=>stateAt(u.id,events));
  const[c,w,h]=surface('map');let ps=[inst.depot,...inst.strips.flatMap(s=>[s.a,s.b])];const x0=Math.min(...ps.map(p=>p[0]))-4,x1=Math.max(...ps.map(p=>p[0]))+4,y0=Math.min(...ps.map(p=>p[1]))-3,y1=Math.max(...ps.map(p=>p[1]))+3,scale=Math.min((w-65)/(x1-x0),(h-42)/(y1-y0)),ox=(w-scale*(x1-x0))/2,oy=(h-scale*(y1-y0))/2;
  const pos=(x,y)=>[ox+(x-x0)*scale,h-oy-(y-y0)*scale];
  function line(a,b,col,width=1,alpha=1,dash=[]){c.globalAlpha=alpha;c.strokeStyle=col;c.lineWidth=width;c.setLineDash(dash);c.beginPath();c.moveTo(...pos(...a));c.lineTo(...pos(...b));c.stroke();c.setLineDash([]);c.globalAlpha=1;}
  inst.geometry.rectangles.forEach(([x,y,rw,rh])=>{let p=pos(x,y+rh);c.fillStyle='#f7f9fd';c.fillRect(p[0],p[1],rw*scale,rh*scale);c.strokeStyle='#e4eaf3';c.lineWidth=1;c.strokeRect(p[0],p[1],rw*scale,rh*scale)});
  const covered={},lengths={};let total=0;inst.strips.forEach(s=>{const len=Math.hypot(s.b[0]-s.a[0],s.b[1]-s.a[1]);lengths[s.id]=len;total+=len;line(s.a,s.b,'#cbd5e6',1,.5)});
  for(const e of events){if(!e.a||!e.b)continue;const col=uidColor(e.uav);if(e.event==='cover'){line(e.a,e.b,col,1.5,.18);if(t>=e.start_s){const f=Math.min(1,(t-e.start_s)/Math.max(1e-9,e.end_s-e.start_s)),p=e.a.map((v,j)=>v+(e.b[j]-v)*f);line(e.a,p,col,2.7,1);const id=e.parent_id||e.strip_id;covered[id]=(covered[id]||0)+Math.hypot(p[0]-e.a[0],p[1]-e.a[1]);}}
    else if(['outbound','transfer','return'].includes(e.event)&&t>=e.start_s){let f=Math.min(1,(t-e.start_s)/Math.max(1e-9,e.end_s-e.start_s));line(e.a,e.a.map((v,j)=>v+(e.b[j]-v)*f),col,1,.4,[3,4]);}}
  const home=pos(...inst.depot);c.fillStyle='#344568';c.fillRect(home[0]-5,home[1]-5,10,10);c.fillStyle='#7f8da4';c.fillText('基站',home[0]+10,home[1]+16);
  states.forEach((s,i)=>{let[x,y]=pos(...s.p);c.strokeStyle=s.failed?'#d95d70':uidColor(s.uid);c.fillStyle=s.failed?'#d95d70':uidColor(s.uid);if(s.failed){c.lineWidth=2.5;c.beginPath();c.moveTo(x-5,y-5);c.lineTo(x+5,y+5);c.moveTo(x-5,y+5);c.lineTo(x+5,y-5);c.stroke();}else{c.beginPath();c.arc(x,y,5,0,Math.PI*2);c.fill();c.strokeStyle='#fff';c.lineWidth=2;c.stroke();}c.fillStyle='#5b6a83';const a=i*2*Math.PI/states.length;c.fillText(s.uid,x+Math.cos(a)*15-5,y+Math.sin(a)*17-8);});
  c.fillStyle='#a0acc0';c.fillText('X / 归一化长度',Math.max(8,w-115),h-5);c.save();c.translate(16,110);c.rotate(-Math.PI/2);c.fillText('Y / 归一化长度',0,0);c.restore();
  const ratio=Math.min(1,Object.values(covered).reduce((a,b)=>a+b,0)/total);$('coverage').textContent=`覆盖 ${(ratio*100).toFixed(1)}%`;$('clock').textContent=`${t.toFixed(1)} / ${horizon.toFixed(1)} s`;$('seek').value=Math.round(t/horizon*1000);
  const full=inst.model.energy_max+inst.model.reserve;$('fleet').innerHTML=states.map(s=>`<div class="drone ${s.failed?'failed':''}"><span class="drone-id">${s.uid}</span><span class="drone-status">${s.status}</span><span class="drone-energy">${(s.battery/full*100).toFixed(1)}%</span><div class="battery"><i style="width:${Math.max(0,s.battery/full*100)}%;background:${s.failed?'#df8e9b':uidColor(s.uid)}"></i><i class="floor" style="left:${inst.model.reserve/full*100}%"></i></div></div>`).join('');$('healthy-count').textContent=`${states.filter(s=>!s.failed).length}架可用 / 共${states.length}架`;
  $('map-state').textContent=view==='baseline'?'无故障原计划':hasFault()?(committed?'恢复计划 v2 已生效':faultShown?'状态已冻结 · 等待提交':'原计划 v1 执行中'):'原计划执行中';$('scenario').classList.toggle('selected',view==='scenario');$('baseline').classList.toggle('selected',view==='baseline');
  drawTimeline(events,horizon);const past=events.filter(e=>e.end_s<=t&&e.event!=='transfer').sort((a,b)=>b.end_s-a.end_s).slice(0,3);$('event-feed').textContent=past.map(e=>`${e.end_s.toFixed(1)}s ${e.uav} ${names[e.event]||e.event}`).join(' · ')||'等待执行事件';
  document.body.dataset.time=t;document.body.dataset.coverage=ratio;document.body.dataset.committed=committed;
}
function drawTimeline(events,horizon){const[g,w,h]=surface('gantt'),ids=result.base.plan.uavs.map(u=>u.id),left=29,right=12,top=25,rowH=(h-43)/ids.length;const px=x=>left+x/horizon*(w-left-right);g.fillStyle='#9aa7bc';for(const f of [0,.5,1])g.fillText((horizon*f).toFixed(0)+'s',Math.min(w-36,px(horizon*f)),13);
  ids.forEach((uid,i)=>{const y=top+i*rowH;g.fillStyle='#8897ac';g.fillText(uid,0,y+rowH*.65);const rows=events.filter(e=>e.uav===uid),packs={};rows.forEach(e=>{if(e.event==='charge'){const x=px(e.start_s),len=px(e.end_s)-x;g.fillStyle='#e6eaf1';g.fillRect(x,y+3,len,rowH-6);g.save();g.beginPath();g.rect(x,y+3,len,rowH-6);g.clip();g.strokeStyle='#b8c3d4';g.lineWidth=1;for(let k=x-rowH;k<x+len+rowH;k+=5){g.beginPath();g.moveTo(k,y);g.lineTo(k+rowH,y+rowH);g.stroke()}g.restore();}
      if(['outbound','cover','transfer','return'].includes(e.event)){const p=packs[e.sortie]||(packs[e.sortie]={a:e.start_s,b:e.end_s,new:e.recovery});p.a=Math.min(p.a,e.start_s);p.b=Math.max(p.b,e.end_s)}});
    Object.values(packs).forEach(p=>{g.fillStyle=uidColor(uid);g.globalAlpha=p.a>t?.2:.8;g.fillRect(px(p.a),y+3,Math.max(.5,px(p.b)-px(p.a)),rowH-6);g.globalAlpha=1;});});
  if(inScenario()){g.strokeStyle='#da8491';g.setLineDash([3,3]);g.beginPath();g.moveTo(px(result.recovery.tau),top-7);g.lineTo(px(result.recovery.tau),h-10);g.stroke();g.setLineDash([])}g.strokeStyle='#4f46e5';g.beginPath();g.moveTo(px(t),top-5);g.lineTo(px(t),h-9);g.stroke();}
function freeze(){if(!hasFault()||view==='baseline'||committed)return;playing=false;$('play').textContent='播放';t=result.recovery.tau;faultShown=true;const r=result.recovery;$('freeze-panel').hidden=false;$('snapshot-time').textContent=`τ = ${number(r.tau)} s`;$('snapshot-summary').textContent=`${r.failed.join('、')}永久退出；提取${r.metrics.residual_tasks}个残余任务。健康机当前动作保持到合法编辑边界，未来原任务归属和相对顺序保留。`;
  const full=result.instance.model.energy_max+result.instance.model.reserve;$('snapshot-body').innerHTML=r.snapshot.map(s=>`<tr><td>${s.uav}${r.failed.includes(s.uav)?' · 故障':''}</td><td>(${s.position.map(x=>x.toFixed(2)).join(', ')})</td><td>${(s.battery/full*100).toFixed(1)}%</td><td>${names[s.status]||s.status}</td><td>${r.failed.includes(s.uav)?'退出':number(s.frozen_until)+' s'}</td></tr>`).join('');$('replan-info').textContent=`${r.policy}已计算：既有架次插入${r.metrics.inserted_tasks}个任务，新增${r.metrics.new_sorties}架次；恢复计算耗时${r.metrics.wall_s.toFixed(4)} s。覆盖、能量、冻结前缀及返航校验均通过。`;draw();$('freeze-panel').scrollIntoView({behavior:matchMedia('(prefers-reduced-motion: reduce)').matches?'auto':'smooth',block:'nearest'});}
function setTime(value){t=Math.max(0,Math.min(duration(),value));if(inScenario()&&!committed&&t>=result.recovery.tau-1e-8){freeze();return;}draw()}
$('play').onclick=()=>{if(!result)return;if(inScenario()&&!committed&&t>=result.recovery.tau-1e-8){freeze();return;}if(t>=duration())t=0;playing=!playing;last=0;$('play').textContent=playing?'暂停':'播放';draw()};
$('restart').onclick=()=>{playing=false;t=0;committed=false;faultShown=false;$('freeze-panel').hidden=true;$('play').textContent='播放';draw()};$('seek').oninput=()=>{if(result)setTime(+$('seek').value/1000*duration())};
$('baseline').onclick=()=>{if(!result)return;playing=false;t=0;view='baseline';$('freeze-panel').hidden=true;$('play').textContent='播放';draw()};$('scenario').onclick=()=>{if(!result)return;playing=false;t=0;view='scenario';$('freeze-panel').hidden=true;$('play').textContent='播放';draw()};
$('commit').onclick=()=>{committed=true;playing=true;last=0;$('freeze-panel').hidden=true;$('play').textContent='暂停';draw()};
$('gantt').onclick=e=>{if(!result)return;const r=$('gantt').getBoundingClientRect();setTime((e.clientX-r.left-45)/(r.width-73)*duration())};
$('export').onclick=()=>{if(!result)return;const blob=new Blob([JSON.stringify(result,null,2)],{type:'application/json'}),a=document.createElement('a');a.href=URL.createObjectURL(blob);a.download='uav-run-'+result.run_id+'.json';a.click();setTimeout(()=>URL.revokeObjectURL(a.href),500)};
new ResizeObserver(()=>draw()).observe($('map'));
function animate(now){if(playing&&result){if(last)setTime(t+(now-last)/1000*(+$('speed').value));if(t>=duration()-1e-8){playing=false;$('play').textContent='重新播放'}draw();}last=now;requestAnimationFrame(animate)}requestAnimationFrame(animate);
fetch('/api/health').then(r=>r.json()).then(v=>{if(!v.ready)throw Error('引擎未就绪');$('connection').textContent='本地引擎已连接';generate()}).catch(e=>{showError('无法连接本地仿真服务：'+e.message);$('map-empty').textContent='请通过“启动平台.cmd”打开。'});
