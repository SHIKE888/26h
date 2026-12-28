const names=['','纯循迹','定点切换','直道入弯','回中整圈','指定点整圈'];
const tasks=['','从 A 出发，绕行一圈触线停车。关闭滚球控制。','静止回中 → +5 cm 连续稳定 1 s → −5 cm 保持。','自动回中，点击确认后开始计时，完整通过 AB 直道，后轴过 B 并入弯后停车。','球位 0 cm，整圈循迹，触线停车后继续稳球。','指定球位，整圈循迹，触线停车后继续稳球。'];
let f=4,r,t=0,playing=true,last=0,runs=[],initial=[0,0,5,5,0,0];
const fixed=x=>x.toFixed(2),secs=x=>fixed(x)+' s';
function button(id,label,fn){const b=document.createElement('button');b.innerHTML=label;b.onclick=fn;$(id).append(b);return b}
;['赛道全景','后方跟车','垂直俯视','滚球侧视','探头特写','前方跟车','整车展示'].forEach((label,n)=>button('views',label,()=>setView(n)));
for(let n=1;n<=5;n++)button('modes','',()=>select(n));
function compute(n){
 const s=runs[n]=simulate(n,initial[n],+$('goal').value,+ $('tau').value,$('curveOn').checked,$('extended').checked);
 $('modes').children[n-1].innerHTML=`<b>F${n}</b> ${names[n]}<small>${s.fail||fixed(s.done-s.startTime)} / ${s.limit} s</small>`;
}
function select(n,keep=false){
 f=n;r=runs[f];if(!keep)setView(f===2?3:f===3?1:0);
 Array.from($('modes').children).forEach((b,i)=>b.classList.toggle('on',i+1===f));
 $('task').textContent=tasks[f];$('initLabel').hidden=f===1;$('goalLabel').hidden=f!==5;$('tauLabel').hidden=f===2;
 $('init').value=initial[f];$('iv').value=initial[f]+' cm';$('gv').value=$('goal').value+' cm';$('tv').value=$('tau').value+' ms';
 $('seek').max=r.end;$('events').replaceChildren();
 r.events.forEach(e=>button('events',`${e.state} ${fixed(e.t)}`,()=>jump(e.t)));
 $('result').innerHTML=(f===2?'':`最大横偏 ${fixed(r.peak)} mm<br>`)+(f>2?`发车至回放结束最大球误差 ${fixed(r.ballPeak)} cm<br>`:'')+(f===3?`后轴终点距 B 纵向 ${fixed((r.data.at(-1).px-1000)/10)} cm`:'');
 $('legend').innerHTML=f===1?'<b>━ 车速 mm/s</b>　<span style="color:#ffba60">━ 横偏 mm（×10）</span>':'<b>━ 球位 cm</b>　┄ 目标 cm　<span style="color:#ffba60">━ 电机 °</span>';
 jump(0,true);
}
function jump(x,run=false){t=Math.max(0,Math.min(r.end,x));playing=run;last=performance.now();$('play').textContent=run?'暂停':t>=r.end?'重播':'播放';paint()}
$('play').onclick=()=>jump(t>=r.end?0:t,!playing);$('reset').onclick=()=>jump(0,true);$('seek').oninput=e=>jump(+e.target.value);
$('init').oninput=e=>{initial[f]=+e.target.value;compute(f);select(f,true)};
$('goal').oninput=()=>{compute(5);select(5,true)};
function all(){for(let n=1;n<=5;n++)compute(n);select(f,true)}
$('extended').onchange=all; $('curveOn').onchange=all; $('zero').oninput=()=>{rig.zero=+$('zero').value;$('zeroV').value=rig.zero+' mm';all()}; $('tau').oninput=all;
const graph=$('graph');graph.onclick=e=>jump(e.offsetX/graph.clientWidth*r.end);
function plot(){
 const w=graph.clientWidth,h=116; if(graph.width!==w*2){graph.width=w*2;graph.height=h*2}
 const g=graph.getContext('2d');g.setTransform(2,0,0,2,0,0);g.clearRect(0,0,w,h);
 const max=f===1?440:($('extended').checked?21:13);g.strokeStyle='#2b4253';g.fillStyle='#90a9b9';g.beginPath();
 for(let i=0;i<=r.end;i+=r.end>15?2:1){const x=i*w/r.end;g.moveTo(x,0);g.lineTo(x,100);g.fillText(i+'s',x+2,112)}g.moveTo(0,50);g.lineTo(w,50);g.stroke();
 function line(key,color,scale=1){g.beginPath();g.strokeStyle=color;g.lineWidth=1.6;for(const d of r.data)g.lineTo(d.t*w/r.end,50-d[key]*scale*50/max);g.stroke()}
 if(f===1){line('speed','#52ebc2');line('line','#ffba60',10)}else{line('m','#ffba60');line('x','#52ebc2');g.setLineDash([4,4]);line('target','#c1d1df');g.setLineDash([])}
 g.fillStyle='white';g.fillRect(t*w/r.end,0,1.6,100);
}
function paint(){
 const d=r.data[Math.round(t*100)],ended=r.done!==null && t>=r.done,failed=r.fail && t>=r.events.at(-1).t;
 $('timerTitle').textContent=`F${f} ${ended?'完成用时':failed?'未完成':f===3 && (r.startTime===null || t<r.startTime)?'回中准备':'任务计时'}　/　限时 ${r.limit} s`;
 $('clock').textContent=secs(Math.max(0,(ended?r.done:failed?r.events.at(-1).t:t)-(r.startTime??t)));
 $('badge').textContent=`F${f}　${f===3 && t===r.startTime && !playing?'已稳住 · 等待确认':d.state}　`+(f===2&&!ended?`稳定 ${secs(Math.max(0,d.dwell-1)/100)}`:`${fixed(d.dist/1000)} m`);
 $('time').textContent=`${fixed(t)} / ${secs(r.end)}`;$('seek').value=t;
 const items=[['左轮 mm/s',d.speed-d.diff],['右轮 mm/s',d.speed+d.diff],['横偏 mm',d.line],['航向 °',d.yaw*180/pi]];
 if([1,4,5].includes(f)&&d.dist>=3700)items.push(['探头中点纵差 mm',d.sensorX],['探头中点横差 mm',d.sensorZ]);
 if(f!==1)items.push(['球位 cm',d.x],['目标 cm',d.target],['电机 °',d.m],['槽角 °',linkage(d.m).tilt*180/Math.PI],['总前馈 °',d.ff],['弯道前馈 °',d.curveFF],['角速度 rad/s',d.yawRate]);
 $('values').innerHTML=items.map(([k,v])=>`<div><small>${k}</small><strong>${fixed(v)}</strong></div>`).join('');
 $('led').innerHTML=Array.from({length:8},(_,j)=>`<i class="${d.mask&(1<<j)?'lit':''}"></i>`).join('');
 plot();renderPose(d,f);
}
function frame(now){if(playing){const prev=t;t=Math.min(r.end,t+Math.max(0,now-last)*.001*+$('rate').value);if(f===3 && r.startTime!==null && prev<r.startTime && t>=r.startTime){jump(r.startTime);$('play').textContent='确认发车'}else if(t>=r.end)jump(r.end)}last=now;paint();requestAnimationFrame(frame)}
setView(6);all();requestAnimationFrame(frame);
