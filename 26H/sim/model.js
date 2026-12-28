// Millimetres on track, cm on beam. 100 Hz control, 1 ms plant.
const clamp=(x,n)=>Math.max(-n,Math.min(n,x)),round=x=>Math.sign(x)*Math.round(Math.abs(x));
const limits=[0,20,8,8,30,30], mm=Math.PI*68/56000;
// Geometry in mm. Zero-to-axle offset is estimated, not the linkage span.
const rig={zero:120,pivot:136,span:148,crank:34.04,dx:21,dy:50,radius:5,half:120};
function linkage(m){
 const {span,crank,dx,dy}=rig,theta=-(m+.8)*Math.PI/180,shaft=span-dx+crank;
 const pinX=shaft-crank*Math.cos(theta),pinY=crank*Math.sin(theta)-dy;
 let h=pinY+dy;
 for(let j=0;j<4;j++)h=pinY+Math.sqrt(dx*dx+dy*dy-(Math.sqrt(span*span-h*h)-pinX)**2);
 return {theta,shaft,pinX,pinY,h,tilt:Math.asin(h/span)};
}
// Walk outward from level in whole motor steps to the last permitted angle.
function tiltStop(dir){
 let n=-7;
 while(Math.abs(n+dir)<=240 && Math.abs(linkage((n+dir)*.1125).tilt)<=5*Math.PI/180)n+=dir;
 return n*.1125;
}
const shaftLimit=Math.floor(20*3200/360)*.1125;
function simulate(f,start,custom,tau=50,curveOn=true,extended=true){
 const [lo,hi]=extended?[-shaftLimit,shaftLimit]:[-12,12];
 let yawRate=0,longAcc=0,previousSpin=0;
 const data=[],events=[],limit=limits[f],scale=20,lag=40,fps=33.4,kp=.24,kv=.105,history=[];
 let target=f===5?custom:0,px=-200,py=0,yaw=0,dist=0,diff=0,spin=0,turn=0,z=0,rate=0,cmd=0,missing=0,seen=false;
 let startTime=f===3?null:0;
 let curve=0,entered=null,phase=0,dwell=0,ticks=0,go=f===1,edge=0,arc=false,lowArc=false,age=0,bar=0,stop=null,done=null,fail='',peak=0,ballPeak=0,rest=0;
 const knots=[125.9562,267.6749,419.0365,567.0152,719.8635];
 function camera(cm){
  const k=Math.max(0,Math.min(3,Math.floor(cm/5)+2)),p=knots[k],d=knots[k+1]-p;
  const raw=round(p+d*(cm/5+2-k));
  const j=raw<knots[1]?0:raw<knots[2]?1:raw<knots[3]?2:3;
  return 400+scale*5*(j-2+(raw-knots[j])/(knots[j+1]-knots[j]));
 }
 const smooth=u=>u>=1?1:u*u*(3-2*u);
 const distance=(u,v)=>Math.hypot(u-clamp(u-500,500)-500,v-400)-400;
 const wheels=[0,0,0,0,0],plans=wheels.slice(),factor=Math.PI*.068/5.6;
 let speed=0,pulse=0,prev=0,plan=0,feed=0,ff=0,motor=0;const acc=Array(24).fill(0);
 function slope(h,z){h.pop();h.unshift(z);return (2*(h[0]-h[4])+h[1]-h[3])*factor*.1}
 function replay(x,v,older,newer){
  older=Math.min(older,240);
  while(older>newer){const k=Math.floor((older-1)/10),end=Math.max(k*10,newer),dt=(older-end)*.001,dv=(acc[k]*scale-.18*v)*dt;x+=(v+.5*dv)*dt;v+=dv;older=end}
  return [x,v];
 }
 let x=f===1?0:start,v=0,m=-.8,a=-.8,valid=false,stamp=0,X=0,V=0,next=0,frame=0;
 for(let i=0;i<=1000*(limit+3+(f===3?15:0));i++){
  history.push(x);
  if(i%10===0){
   const t=i/1000,c=Math.cos(yaw),s=Math.sin(yaw),u=px+200*c,b=py+200*s;
   let mask=0;
   for(let j=0;j<8;j++){
    const r=(j-3.5)*15,h=u-r*s,k=b+r*c;
    if(Math.abs(distance(h,k))<=9 || (Math.abs(h)<=9 && Math.abs(k)<=25))mask|=1<<j;
   }
   if(f!==1 && i>=next+lag){
    const now=next+lag,q=camera(history[next]),ms=now-stamp;
    if(!valid){X=q;V=0}else{
     [X,V]=replay(X,V,40+ms,40);const r=q-X;X+=.7*r;V=clamp(V+(Math.abs(V)<scale && Math.abs(r)<.06*scale?.10:.24)*r*1000/ms,800);
    }
    stamp=now;valid=true;next=Math.floor(++frame*1000/fps);
   }
   const [xp,vp]=replay(X,V,40+i-stamp,0),err=xp-400-target*scale;
   if(!go && !fail && done===null){
    dwell=valid && Math.abs(X-400-target*scale)<=(f===2?16:6) && Math.abs(V)<=12?dwell+1:0;
    if(f===2 && dwell>=(phase===1?101:21)){
     phase++;dwell=0;if(phase===3)done=t;else target=phase===1?5:-5;
    }else if(f!==2 && dwell>=16){if(f===3)startTime=t;go=true};
   }
   if(go && stop===null){
    ticks++;
    let bits=mask.toString(2),isBar=/^1{3,4}0*$/.test(bits);
    if((isBar || mask===0x14 || mask===0x28 || mask===0x2c) && dist<65 && ticks<110)bits='11000';
    else if(f!==3 && dist>=3700 && (bar>=2||isBar)){
     if(!bar){edge=dist;arc=mask===0x70;lowArc=f===1&&mask===0x0e;age=0}
     bar++;const fast=f===1,advance=lowArc?17:arc?(fast?13:20):(fast?2:8);
     if(++age>(fast?25:140)||dist<edge-2)fail='停车定位超时';
     if(bar>=2&&dist-edge>=advance)stop=t;
     if(mask&&mask!==255)bits=lowArc?'1100':arc?'1100000':'11000';
    }else bar=0;
    if(f===3){
     if(dist>1020 && ([1,2,3,4,6,12].includes(mask)||mask===32||mask===48||mask===64||mask===96||mask===128||mask===192))curve++;
     else if(curve<5)curve=0;
     if(curve>=5 && px>1000 && dist>=1230 && Math.abs(yaw)>.2 && entered===null)entered=t;
     if(ticks>=745 || dist>=1380){stop=t;if(entered===null || px<=1000)fail='未通过弯道入口'}
    }
    const cruise=f===1?760:600;
    let base=f>=4?600-Math.trunc(535*smooth(Math.max(0,(dist-3750)/500))):cruise-Math.trunc((cruise-350)*smooth(Math.max(0,(dist-3800)/370)));
    if(f!==1)base=round(base*smooth(Math.min(ticks,f===3?745-ticks:172)/172));
    const ids=Array.from({length:8},(_,j)=>j).filter(j=>parseInt(bits,2)&(1<<j));
    if(dist>=4650 || (ticks>100 && ids.length>=3 && ids.length<=5))fail='里程或横线异常';
    if(!/^1{1,5}0*$/.test(bits)){
     if(++missing>=15)fail='丢线';if(missing>3){cmd=Math.max(0,cmd-5);turn*=.9}cmd=Math.min(cmd,base);
    }else{
     const obs=ids.reduce((h,j)=>h+j-3.5,0)/ids.length;
     if(!seen||missing){z=obs;rate=0}else{const step=(f===1?.42:.55)*(obs-z);z+=step;rate+=(f===1?.20:.28)*(step-rate)}
     seen=true;missing=0;cmd=cmd?Math.min(cmd+6,base):base;
     const sign=Math.sign(z),mag=Math.abs(z),bend=f===1&&sign*turn>.18*cmd&&mag>=.45&&mag<=1.7;
     const desired=cmd*(bend?sign*(.25+.09*(mag-1))+.60*rate:clamp(.24*z+(f===1?1.6:1.25)*rate,.65));
     turn+=clamp((f===1?.28:1)*(desired-turn),(bend?.022:f===1?.04:.065)*cmd);
    }
    turn=clamp(turn,.65*cmd);plan=cmd;
   }
   if(go){peak=Math.max(peak,Math.abs(distance(u,b)));ballPeak=Math.max(ballPeak,Math.abs(x-target))}
   if(stop!==null && done===null){
    rest=(speed+Math.abs(diff))*mm*100<5?rest+1:0;
    if(rest>=10 && !fail)done=t;
   }
   if(startTime===null && t>=15 && !fail)fail='回放内未稳球';
   if(done===null && !fail && startTime!==null && t-startTime>=limit)fail='超时';
   if(fail && stop===null)stop=t;
   if(stop!==null)plan=turn=0;
   const count=round(pulse),meas=slope(wheels,count-prev),req=slope(plans,plan);prev=count;
   const wheelDelta=round(pulse+spin/mm)-round(pulse-spin/mm);
   yawRate+=.35*(clamp((wheelDelta-previousSpin)*mm*100/173,2)-yawRate);previousSpin=wheelDelta;
   const curveAcc=curveOn&&valid&&stop===null?clamp(-(yawRate**2)*(rig.zero+clamp((X-400)*10/scale,115))*.001,.15):0;
   if(f!==1)longAcc+=.35*(clamp(.65*req+.35*meas,.4)-longAcc);
   feed=stop===null?clamp(longAcc+curveAcc,.4):0;
   const delta=a+.8-motor;acc.pop();acc.unshift(2.3*(motor+.15*delta)-71.43*feed);motor+=.2875*delta;
   ff=valid?clamp(25.4*.70*feed,7):0;
   // F3 uses the F2 rolling-speed envelope, including during pre-centering.
   const position=f===3?clamp(kp*err+.30*(err-clamp(err,16)),kv*116):kp*err;
   const correction=valid?-position-kv*vp+ff:0;
   a+=clamp(Math.max(lo,Math.min(hi,-.8+correction))-a,f===3?.5625:1.5);
   const state=fail || (done!==null?'完成 · 保持':f===2?['回中','+5 cm 驻留','−5 cm 稳定'][phase]:!go?'发车前稳球':stop!==null?(f===3?'入弯制动':'停车制动'):bar>=2?'中点对位':entered!==null?'后轴入弯':dist>=(f>=4?3750:3800)||f===3&&ticks>573?'减速':ticks<=172&&f!==1?'平滑起步':'循迹');
   if(state!==events.at(-1)?.state)events.push({state,t});
   data.push({t,sensorX:u,sensorZ:b,px,py,yaw,dist,spin,x,v,target,m,ff,curveFF:25.4*.70*curveAcc,yawRate,mask,speed:speed*mm*100,diff:diff*mm*100,line:distance(u,b),state,dwell});
   if(t>=(done??(fail?stop:Infinity))+2)break;
  }
  const ds=(plan-speed)/tau;speed+=ds;diff+=(Math.trunc(turn)-diff)/tau;pulse+=speed*.1;
  const step=speed*mm*.1;dist+=step;spin+=diff*mm*.1;yaw=2*spin/173;px+=step*Math.cos(yaw);py+=step*Math.sin(yaw);
  if(f===1)continue;
  m+=(round(a/.1125)*.1125-m)/30;
  const {tilt}=linkage(m);
  
  const omega=2*diff*mm*100/173;
  v+=.001*(-71.43*(ds*10*factor-omega**2*((rig.zero-rig.pivot+(rig.pivot+10*x)*Math.cos(tilt))*.001))*Math.cos(tilt)-700.7*Math.sin(tilt)-.18*v);x+=.001*v;
  if(Math.abs(x)*10>rig.half-rig.radius && !fail && done===null)fail='球越界';
 }
 return {startTime,entered,f,data,events,done,fail,limit,stop,peak,ballPeak,end:data.at(-1).t};
}

