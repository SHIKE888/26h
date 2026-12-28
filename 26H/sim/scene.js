const $=id=>document.getElementById(id),T=THREE,pi=Math.PI;
const scene=new T.Scene(),camera=new T.PerspectiveCamera(40,1,1,14000),renderer=new T.WebGLRenderer({antialias:true});
renderer.setPixelRatio(Math.min(devicePixelRatio,1.7));$('scene').append(renderer.domElement);
scene.background=new T.Color(0x203345);
scene.add(new T.HemisphereLight(0xeef8ff,0x9098ad,2));
const sun=new T.DirectionalLight(0xfff5e5,2.1);sun.position.set(350,900,470);scene.add(sun);
function group(parent,x=0,y=0,z=0){let g=new T.Group();parent.add(g);g.position.set(x,y,z);return g}
function mesh(p,geo,col,x,y,z){const o=new T.Mesh(geo,col.isMaterial?col:new T.MeshStandardMaterial({color:col,roughness:.46,metalness:.18}));p.add(o);o.position.set(x,y,z);return o}
function box(p,x,y,z,w,h,d,col){return mesh(p,new T.BoxGeometry(w,h,d),col,x,y,z)}
function axle(p,x,y,z,r,d,col){const o=mesh(p,new T.CylinderGeometry(r,r,d,40),col,x,y,z);o.rotation.x=pi/2;return o}
const dark=0x172333,metal=0xafc2d0,teal=0x00c7ce,gold=0xff922e;
const board=document.createElement('canvas');board.width=4096;board.height=2234;const ctx=board.getContext('2d');ctx.scale(4096/2200,2234/1200);ctx.translate(600,200);ctx.fillStyle='#e9eff0';ctx.fillRect(-600,-200,2200,1200);
ctx.strokeStyle='#cfdbde';ctx.lineWidth=.8;ctx.beginPath();
for(let x=-600;x<=1600;x+=100){ctx.moveTo(x,-200);ctx.lineTo(x,1000)}for(let y=-200;y<=1000;y+=100){ctx.moveTo(-600,y);ctx.lineTo(1600,y)}ctx.stroke();
ctx.beginPath();ctx.moveTo(0,0);ctx.arc(1000,400,400,-pi/2,pi/2);ctx.arc(0,400,400,pi/2,pi*1.5);ctx.closePath();ctx.strokeStyle=ctx.fillStyle='#101821';ctx.lineWidth=18;ctx.stroke();ctx.fillRect(-9,-25,18,50);
ctx.fillStyle='#547580';ctx.font='bold 34px Arial';for(const [l,x,y] of [['A',-12,-58],['B',990,-58],['C',990,890],['D',-12,890]])ctx.fillText(l,x,y);
ctx.font='bold 66px Arial';ctx.fillStyle='#bccdd1';ctx.fillText('26H   /   →',350,420);
const texture=new T.CanvasTexture(board);texture.colorSpace=T.SRGBColorSpace;texture.anisotropy=8;
const floor=mesh(scene,new T.PlaneGeometry(2200,1200),new T.MeshBasicMaterial({map:texture}),500,0,400);floor.rotation.x=-pi/2;box(scene,500,-20,400,2210,39,1210,0x496076);
const grid=new T.GridHelper(12000,120,0x344a5d,0x2a4255);grid.geometry.computeBoundingSphere();grid.position.y=-43;scene.add(grid);
const car=group(scene),wheels=[],leds=[];
const shadow=mesh(car,new T.CircleGeometry(1,36),new T.MeshBasicMaterial({transparent:true,depthWrite:false,opacity:.19,color:0x0b1a2b}),68,.4,0);shadow.renderOrder=2;shadow.rotation.x=-pi/2;shadow.scale.set(155,103,1);
for(const sign of [-1,1]){
 const w=group(car,0,34,86.5*sign);wheels.push(w);axle(w,0,0,0,33.6,23,0x10151d);axle(w,0,0,0,25,24,0x00bcca);axle(w,0,0,0,20,25,dark);axle(w,0,0,0,7,29,gold);
 for(let n=0;n<6;n++){const spoke=group(w);spoke.rotation.z=n*pi/3;box(spoke,13,0,0,17,4,26,0x2a3543)}
 axle(car,0,34,42*sign,13,57,metal);axle(car,148,11,33*sign,11,10,dark);axle(car,148,11,33*sign,6,11,metal);box(car,148,41,25*sign,12,62,4,metal);axle(car,148,11,26*sign,3,7,gold);
}
const brass=0xec9a38,cream=0xfff8d9;
function column(p,x,y,z,r,h,color){return mesh(p,new T.CylinderGeometry(r,r,h,16),color,x,y,z)}
function cable(p,points,r,col){return mesh(p,new T.TubeGeometry(new T.CatmullRomCurve3(points.map(a=>new T.Vector3(...a))),Math.max(36,points.length*3),r,7,false),col,0,0,0)}
function plate(y){
 const shape=new T.Shape();shape.moveTo(-55,-82);for(const [x,z] of [[-42,-95],[162,-95],[185,-70],[185,70],[162,95],[-42,95],[-55,82],[-55,-82]])shape.lineTo(x,z);
 for(let i=0;i<15;i++)for(let j=-5;j<=5;j++){
  const x=-42+i*15,z=j*16;if(Math.abs(z)>65&&x>155)continue;
  const hole=new T.Path();hole.absarc(x,z,((i===6||i===9)&&!j)?6:1.9,0,2*pi,false);shape.holes.push(hole)
 }
 const deck=mesh(car,new T.ExtrudeGeometry(shape,{depth:3,bevelEnabled:false,curveSegments:5}),new T.MeshStandardMaterial({color:y>90?0x34485b:0x111b29,roughness:.38,metalness:.52}),0,y,0);deck.rotation.x=-pi/2;
}
plate(72);plate(124);
const accent=0x00d3d9;
for(let sign of [-1,1]){
 box(car,60,125,95*sign,195,1.4,1,accent);box(car,80,73,95*sign,155,1.3,1,accent);
 // T deck and sensor hangers.
 box(car,201,125.5,sign*43,32,3,24,0x263d51);
 for(const x of [176,196,212])column(car,x,128,sign*43,2,2,brass);
 box(car,174,46,sign*36,8,52,6,metal);box(car,181,18,sign*36,23,4,8,dark);
 box(car,93,62.5,sign*11,69,19,19,0x16417a);
 for(const x of [-42,153]){column(car,x,99.5,sign*80,3,49,metal);for(const y of [76.5,122.5,128.5])column(car,x,y,sign*80,4,3,brass)}
 box(car,0,59.5,sign*46,44,25,32,dark);axle(car,0,34,71.25*sign,4,1.5,gold);
 const w=wheels[sign===1?1:0];for(let j=0;j<30;j++){let lug=group(w);lug.rotation.z=2*pi*j/30;box(lug,33.45,0,0,1,3.7,22,0x23272b)}
}
box(car,227,125.5,0,20,3,148,0x263d51);box(car,237.5,125.5,0,1,2,140,accent);
for(let j=-6;j<=6;j++)column(car,227,127.7,j*10,2,1.4,dark);
for(const x of [15,136])for(const z of [-38,38]){column(car,x,76.75,z,3,3.5,brass);column(car,x,96.5,z,3,2,metal)}
box(car,82,87,0,150,17,87,0x172129);box(car,76,99,0,139,3,95,0x155146);
for(let i=0;i<8;i++){box(car,25+i*14,104,8,9,7,24,dark);box(car,25+i*14,105,39,9,9,10,cream)}
for(let i=0;i<5;i++)cable(car,[[25+i*14,108,40],[53+i*10,113,89],[80+i*3,96,98],[123,83,43]],1.2,[0xb32325,dark,0x2257be,0xffbe23,cream][i]);
box(car,201,18,0,17,4,126,0x125455);
for(let i=0;i<8;i++){
 const z=(i-3.5)*15;box(car,200,13,z,10,6,9,dark);
 for(const x of [198,202])column(car,x,9,z,1.75,2,0x435469);
 leds.push(box(car,200,22.5,z,9,5,8,new T.MeshBasicMaterial()));
}
box(car,200,20.25,0,14,.5,1.2,gold);box(car,200,20.25,0,1.2,.5,7,gold);
const datum=mesh(car,new T.RingGeometry(1.7,2.7,32),new T.MeshBasicMaterial({color:gold,side:T.DoubleSide}),200,.45,0);datum.rotation.x=-pi/2;
// Everything on the upper platform is referenced to the fixed hinge.
const mount=group(car,rig.zero-rig.pivot,211,0),beam=group(mount),shaft=linkage(-.8).shaft;
for(let s of [-1,1]){
 column(mount,0,-45.5,s*12,2.5,77,brass);for(let y of [-7,-38,-70])column(mount,0,y,s*12,3.1,5,brass);
 box(mount,0,-2,s*12,10,10,3,metal);
}
axle(mount,0,0,0,2.4,34,metal);box(beam,9,-1,0,24,4,19,metal);
box(mount,shaft,-50,-8,43,44,42,dark);box(mount,shaft,-78,-8,42,12,41,0x15191c);axle(mount,shaft,-50,13.5,14,1,metal);axle(mount,shaft,-50,15,4,2,metal);
for(let i=0;i<8;i++){const a=i*pi/4;axle(mount,shaft+18*Math.cos(a+pi/8),-50+18*Math.sin(a+pi/8),13.5,1.35,1,dark)}
box(beam,rig.span,-4.5,0,12,11,18,dark);axle(beam,rig.span,-7.5,8,2.5,28,metal);box(beam,rig.span,-3.75,23,7,14,3,metal);axle(beam,rig.span,0,26,2,5,brass);
const arm=box(mount,0,0,16,rig.crank,8,3,brass),rod=box(mount,0,0,26,Math.hypot(rig.dx,rig.dy),6,3,brass),pin=axle(mount,0,0,22,2.5,15,metal);
axle(mount,shaft,-50,17,3,3,dark);
const mast=rig.pivot+2, tower=group(mount);
column(tower,mast,79.5,74,3,324,metal);column(tower,mast,-80,74,9,8,metal);box(tower,mast,245,37,29,7,88,dark);
box(tower,mast,249.5,15,24,2,27,metal);
for(const y of [252,264])box(tower,mast,y,15,79,3,62,0x142735);
for(let j=-8;j<=8;j++)box(tower,mast+3*j,258,39,1.3,10,9,metal);
for(const x of [-35,35])for(const z of [-11,41])column(tower,mast+x,258,z,1.7,16,brass);
box(tower,mast,268,15,82,5,62,dark);box(tower,mast,271,15,76,1,56,0x091420);box(tower,mast,266,46.5,75,1,1,accent);
box(tower,mast+31,246,0,31,9,30,0x18393a);column(tower,mast+31,237,0,8,9,dark);column(tower,mast+31,231.5,0,5,2,0x126a8f);
for(let i=0;i<3;i++){
 const pts=[[mast-20+i*4,-81,86],[mast-17+i*4,-73,88],[mast-5,-67,80]];
 box(tower,mast-20+i*4,-82,86,4,4,6,dark);
 for(let k=0;k<=129;k++){let a=k*.21+i*2.09;pts.push([mast+5*Math.cos(a),-64+2.4*k,74+5*Math.sin(a)])}
 pts.push([mast+17,238,68],[mast+21,247,54],[mast+21,252,46]);cable(tower,pts,1.26,[dark,0x922124,cream][i]);
}
// 1 cm divisions, physical 240 mm measuring range and 10 mm rolling sphere.
const ruler=document.createElement('canvas');ruler.width=2048;ruler.height=112;const ink=ruler.getContext('2d');ink.fillStyle='#fffefa';ink.fillRect(0,0,2048,112);ink.fillStyle='#1a2435';ink.textAlign='center';ink.font='bold 38px Arial';
for(let j=-24;j<=24;j++){const x=1024+j*40;ink.fillRect(x-1,0,3,j%2?16:40);if(!(j%2))ink.fillText(j/2,x,89)}
const marks=new T.CanvasTexture(ruler);marks.colorSpace=T.SRGBColorSpace;marks.anisotropy=8;
box(beam,rig.pivot,3,0,251,4,25,cream);// Apply graduations directly to the +Z face, not a second nearly coplanar sheet.
const rulerBody=box(beam,rig.pivot,2,13,256,11,1,metal);
const faces=Array(6).fill(rulerBody.material);
faces[4]=new T.MeshBasicMaterial({map:marks});rulerBody.material=faces;
for(const side of [-1,1]){box(beam,rig.pivot,6.5,side*11,240,3,2,cream);box(beam,rig.pivot+side*121,9,0,2,8,24,cream)}
const ball=mesh(beam,new T.SphereGeometry(rig.radius,48,32),new T.MeshPhongMaterial({color:0x475262,specular:0xffffff,shininess:55}),rig.pivot,10,0);
const shine=new T.PointLight(0xffffff,16000,450);shine.position.set(100,170,135);mount.add(shine);
const aim=group(beam);mesh(aim,new T.ConeGeometry(2.5,5,16),teal,0,22,0).rotation.z=pi;box(aim,0,8.4,-11,2,.8,2,teal);
renderer.shadowMap.enabled=true;renderer.shadowMap.type=T.PCFSoftShadowMap;sun.castShadow=true;sun.shadow.mapSize.set(1024,1024);Object.assign(sun.shadow.camera,{left:-390,right:390,top:390,bottom:-390,near:10,far:1900});sun.shadow.camera.updateProjectionMatrix();sun.shadow.bias=-.00012;sun.shadow.normalBias=.35;scene.add(sun.target);
car.traverse(o=>{if(o.isMesh&&o!==shadow&&o!==datum&&o.parent!==aim){o.castShadow=true;o.receiveShadow=true}});
const matte=mesh(scene,new T.PlaneGeometry(2200,1200),new T.ShadowMaterial({opacity:.24,depthWrite:false,polygonOffset:true,polygonOffsetFactor:-1,polygonOffsetUnits:-1}),500,0,400);matte.rotation.x=-pi/2;matte.receiveShadow=true;matte.renderOrder=1;
// Keep close-up camera outside solid parts. Probe from outside toward the
// focus so front-facing triangles are hit even if the requested eye is inside.
const solids=[],probe=new T.Raycaster(),outward=new T.Vector3(),hits=[];
car.traverse(o=>{if(o.isMesh&&o.castShadow)solids.push(o)});
function orbitDistance(center,dir,requested){
 if(requested>680)return requested;
 car.updateMatrixWorld(true);
 probe.ray.origin.copy(center).addScaledVector(dir,700);
 probe.ray.direction.copy(dir).negate();probe.far=700-requested+12;
 hits.length=0;probe.intersectObjects(solids,false,hits);
 const hit=hits.find(h=>h.object.visible && (tower.visible||h.object.parent!==tower));
 return hit?Math.max(requested,712-hit.distance):requested;
}
// Fit the lower chassis as well as the mast, including perspective at low angles.
// Each local bounding box is [xmin,xmax,ymin,ymax,zmin,zmax].
const chassisBounds=[[-56,239,0,134,-102,102],[-100,281,135,248,-30,90],[-2,186,242,486,-18,86]];
const trackBounds=[[-605,1605,-40,0,-205,1005]];
const rightAxis=new T.Vector3(),upAxis=new T.Vector3(),corner=new T.Vector3();
function fitRadius(world,center,theta){
 rightAxis.set(Math.cos(theta),0,-Math.sin(theta));upAxis.crossVectors(outward,rightAxis);
 const tan=Math.tan(camera.fov*pi/360),mx=tan*camera.aspect*.94,my=tan*.89;
 let distance=0;
 function include(boxes,local){
  for(const b of boxes)for(let k=0;k<8;k++){
   corner.set(b[k&1],b[2+((k>>1)&1)],b[4+(k>>2)]);
   if(local)corner.applyMatrix4(car.matrixWorld);
   corner.sub(center);
   distance=Math.max(distance,corner.dot(outward)+Math.max(Math.abs(corner.dot(rightAxis))/mx,Math.abs(corner.dot(upAxis))/my));
  }
 }
 car.updateWorldMatrix(true,false);
 if(world)include(trackBounds,false);
 include(chassisBounds,true);
 return distance;
}
let view=0,az=0,el=0,zoom=1;
const presets=[[500,0,400,0,1.04,1850],[75,215,0,-.85,.38,825],[500,0,400,0,1.5707,1730],[rig.zero,205,0,.49,.38,305],[200,11,0,pi/2,.31,192],[90,215,0,2.43,.47,825],[82,230,0,.72,.34,845]];
function setView(n){view=n;az=el=0;zoom=1;[...$('views').children].forEach((b,i)=>b.classList.toggle('on',i===n))}
const surface=renderer.domElement;
surface.onpointerdown=e=>surface.setPointerCapture(e.pointerId);
surface.onpointermove=e=>{if(surface.hasPointerCapture(e.pointerId)){az-=e.movementX*.009;el=Math.max(.04-presets[view][4],Math.min(pi/2-presets[view][4],el+e.movementY*.008))}};
surface.onwheel=e=>{e.preventDefault();zoom=Math.min(3,Math.max(.25,zoom*Math.exp(e.deltaY*.001)))};surface.ondblclick=()=>setView(view);
new ResizeObserver(()=>{const {clientWidth:w,clientHeight:h}=$('scene');if(!w||!h)return;renderer.setSize(w,h,false);camera.aspect=w/h;camera.updateProjectionMatrix()}).observe($('scene'));
function renderPose(d,f){
 car.position.set(d.px,0,d.py);car.rotation.y=-d.yaw;
 wheels.forEach((w,j)=>w.rotation.z=-(d.dist+(j?-1:1)*d.spin)/34);
 datum.visible=view===4;leds.forEach((l,j)=>l.material.color.set(d.mask&(1<<j)?0xff8920:0x253549));
 mount.position.x=rig.zero-rig.pivot;
 sun.target.position.copy(car.position);sun.position.copy(car.position).add(new T.Vector3(350,900,470));
 const {pinX,pinY,tilt,theta:crankAngle}=linkage(d.m);
 beam.rotation.z=tilt;arm.rotation.z=-crankAngle;arm.position.set((pinX+shaft)/2,(pinY-rig.dy)/2,16);pin.position.set(pinX,pinY,22);
 const end=rig.span*Math.cos(tilt),h=rig.span*Math.sin(tilt);
 rod.position.set((pinX+end)/2,(pinY+h)/2,26);rod.rotation.z=Math.atan2(h-pinY,end-pinX);
 aim.visible=ball.visible=f!==1;aim.position.x=rig.pivot+10*d.target;ball.position.x=rig.pivot+10*d.x;ball.rotation.z=-d.x*10/rig.radius;
 const [x,y,z,a,e,r]=presets[view],world=view===0||view===2,center=new T.Vector3(view===3?rig.zero:x,y,z);if(!world)car.localToWorld(center);
 // Rearward probe shots look through the chassis; keep this inspection orbit on the front half.
 if(view===4)az=Math.max(-1.46,Math.min(1.46,az));
 const theta=a+az-(world?0:d.yaw),phi=Math.min(view===4?.96:1.5707,Math.max(view===3?.18:.04,e+el)),radius=r*Math.max(view===4?.64:view===3?.42:0,zoom)*Math.max(1,(world?1.85:1.35)/camera.aspect);
 outward.set(Math.sin(theta)*Math.cos(phi),Math.sin(phi),Math.cos(theta)*Math.cos(phi));
 // Cut away only the foreground camera tower in the beam inspection view.
 tower.visible=view!==3||Math.cos(a+az)<=0;
 const frameRadius=view===3||view===4?radius:fitRadius(world,center,theta)*zoom;
 const eye=world?Math.max(frameRadius,Math.min(1350,520/Math.sin(phi))):orbitDistance(center,outward,frameRadius);
 // Do not move the near plane up to the car: it slices the foreground
 // track when zooming out in follow views. Include the full ground grid.
 camera.position.copy(center).addScaledVector(outward,eye);
 camera.near=Math.min(16,Math.max(1,eye*.005));
 camera.far=camera.position.distanceTo(grid.position)+grid.geometry.boundingSphere.radius+100;
 camera.updateProjectionMatrix();camera.lookAt(center);renderer.render(scene,camera);
}
