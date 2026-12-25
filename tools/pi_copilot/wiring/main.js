const $=i=>document.getElementById(i), P=2.54, V=(x,y,z)=>new THREE.Vector3(x,y,z);
const scene=new THREE.Scene(); scene.background=new THREE.Color('#b9c3ce');
const cam=new THREE.PerspectiveCamera(32,1,1,3000); cam.up.set(0,0,1);
const gl=new THREE.WebGLRenderer({antialias:true}); gl.shadowMap.enabled=true; $('view').prepend(gl.domElement);
const orb=new THREE.OrbitControls(cam,gl.domElement); orb.enableDamping=true; orb.maxPolarAngle=1.5; orb.minDistance=40; orb.maxDistance=600;
scene.environment=new THREE.PMREMGenerator(gl).fromScene(new THREE.RoomEnvironment(),.04).texture;scene.environmentIntensity=.42; const sun=new THREE.DirectionalLight('#fff',1.7); sun.position.set(-80,-60,220); sun.castShadow=true;
Object.assign(sun.shadow.camera,{left:-150,right:150,top:120,bottom:-140,far:500}); sun.shadow.mapSize.set(2048,2048); scene.add(sun);
const mat=(c,o={})=>new THREE.MeshStandardMaterial({color:c,roughness:.6,...o}), METAL=mat('#c9ced6',{metalness:.8,roughness:.3});
const add=(g,geo,m,x=0,y=0,z=0)=>{const o=new THREE.Mesh(geo,m);o.position.set(x,y,z);o.castShadow=o.receiveShadow=true;g.add(o);return o};
const box=(g,w,d,h,m,x,y,z)=>add(g,new THREE.BoxGeometry(w,d,h),typeof m==='string'?mat(m):m,x,y,z+h/2);
const cyl=(g,r,h,m,x,y,z,r2=r)=>{const o=add(g,new THREE.CylinderGeometry(r2,r,h,28),typeof m==='string'?mat(m):m,x,y,z+h/2);o.rotation.x=Math.PI/2;return o};
// a flat drawing laid on top of something: draw in millimetres, y up
const print=(g,w,d,x,y,z,fn,bg)=>{const k=18,c=document.createElement('canvas');c.width=w*k;c.height=d*k;const q=c.getContext('2d');if(bg){q.fillStyle=bg;q.fillRect(0,0,c.width,c.height)}
 q.scale(k,k);q.translate(w/2,d/2);const t=(s,tx,ty,size,col,rot=0,bold)=>{q.save();q.translate(tx,-ty);q.rotate(-rot);q.fillStyle=col;q.font=(bold?'700 ':'600 ')+size+'px system-ui,Segoe UI,sans-serif';q.textAlign='center';q.textBaseline='middle';q.fillText(s,0,0);q.restore()};
 const r=(rx,ry,rw,rh,col)=>{q.fillStyle=col;q.fillRect(rx-rw/2,-ry-rh/2,rw,rh)};fn(t,r,q);const tx=new THREE.CanvasTexture(c);tx.colorSpace=THREE.SRGBColorSpace;tx.anisotropy=8;
 const o=new THREE.Mesh(new THREE.PlaneGeometry(w,d),new THREE.MeshStandardMaterial({map:tx,roughness:.8,transparent:true,polygonOffset:true,polygonOffsetFactor:-2}));o.position.set(x,y,z+.06);g.add(o);return o};
const table=add(scene,new THREE.PlaneGeometry(900,900),mat('#8b98a8',{roughness:1}));table.castShadow=false;
const parts=[]; const part=(step,name,tip)=>{const g=new THREE.Group();g.userData={step,name,tip};scene.add(g);parts.push(g);return g};

// ---- where every hole is ----
const COL={a:13.97,b:11.43,c:8.89,d:6.35,e:3.81,f:-3.81,g:-6.35,h:-8.89,i:-11.43,j:-13.97}, STRIP={'F+':22,'F-':19.4,'N+':-19.4,'N-':-22};
const TOP=8.5, SX=14, SY=-66, STOP=18.1, rowX=r=>(15.5-r)*P, stripX=k=>(14-(k-1)-Math.floor((k-1)/5))*P, smallX=n=>SX+(n-9)*P;
const JX=-78, JY=-52, joyAt=n=>V(JX+17.5+6,JY+5.08-JOY.indexOf(n)*P,6.4);
const SL={}; // small board: which of the free holes behind the pin
const at=(h,k)=>{let m;if(h.startsWith('JOY:'))return joyAt(h.slice(4));if(STRIP[h]!==undefined)return V(stripX(k),STRIP[h],TOP);if(h[0]==='S')return V(smallX(+h.slice(1)),SY-13.97+3*P,STOP);m=h.match(/^([a-j])(\d+)$/);return V(rowX(+m[2]),COL[m[1]],TOP)};

// ---- long board ----
{const g=part(1,'Long breadboard',V(-32,0,TOP));box(g,82.5,54.6,TOP,'#f7f7f4',0,0,0);
 print(g,82.5,54.6,0,0,TOP,(t,r)=>{r(0,0,80,2.6,'#dcdcd6');for(const [y,c] of [[24.4,'#d92525'],[17.2,'#1f6fd0'],[-17.1,'#d92525'],[-24.6,'#1f6fd0']])r(0,y,74,.45,c);
  for(const x of [-39.3,39.3]){t('+',x,22.6,3,'#d92525',0,1);t('–',x,19,3,'#1f6fd0',0,1);t('+',x,-19,3,'#d92525',0,1);t('–',x,-22.6,3,'#1f6fd0',0,1);for(const l in COL)t(l,x,COL[l],1.9,'#444')}
  for(let i=1;i<=30;i++){for(const l in COL)r(rowX(i),COL[l],1.05,1.05,'#3a3f45');t(String(i),rowX(i),16,1.45,'#333');t(String(i),rowX(i),-15.95,1.45,'#333')}
  for(let k=1;k<=25;k++)for(const s in STRIP)r(stripX(k),STRIP[s],1.05,1.05,'#3a3f45')})}
// ---- Nano, USB end over row 1 ----
{const g=part(1,'Arduino Nano',V(10,1.27,14)),y=1.27,cx=rowX(8);box(g,44,18,1.6,'#1b4f9c',cx+1,y,TOP+2.5);for(const l of 'cg')box(g,15*P,2.5,2.5,'#1a1a1a',cx,COL[l],TOP);
 for(let i=1;i<=15;i++)for(const l of 'cg')cyl(g,.75,.5,METAL,rowX(i),COL[l],TOP+4.1);
 box(g,9.2,7.7,3.9,METAL,cx+21.5,y,TOP+4.1);const chip=box(g,7,7,1.2,'#22252a',cx-1,y,TOP+4.1);chip.rotation.z=Math.PI/4;box(g,3.5,6,1.4,METAL,cx-8,y,TOP+4.1);
 for(let i=0;i<3;i++)for(let j=0;j<2;j++)cyl(g,.35,8,METAL,cx-18+j*P,y+(i-1)*P,TOP+4.1);
 print(g,44,18,cx+1,y,TOP+4.1,t=>{NANO_L.forEach((n,i)=>t(n,rowX(i+1)-cx-1,5.35,1.25,'#fff',Math.PI/2,1));NANO_R.forEach((n,i)=>t(n,rowX(i+1)-cx-1,-5.35,1.25,'#fff',Math.PI/2,1))})}
// ---- joystick ----
{const g=part(3,'Joystick',V(JX,JY,38));box(g,34,26,1.6,'#17191d',JX,JY,5);for(const x of [-14,14])for(const y of [-10,10])cyl(g,1.6,5,'#e9e9e6',JX+x,JY+y,0);box(g,16,16,11,'#2a2d33',JX-2,JY,6.6);cyl(g,8,6,'#33373d',JX-2,JY,17.6,5);cyl(g,3,8,'#222',JX-2,JY,22);
 const cap=cyl(g,11,5,'#1d1f23',JX-2,JY,30,8);cap.scale.set(1,1,1);JOY.forEach(n=>{const p=joyAt(n);box(g,9,.6,.6,METAL,p.x-3.5,p.y,6.4)});print(g,34,26,JX,JY,6.6,t=>JOY.forEach((n,i)=>t(n,13.6,5.08-i*P,1.7,'#fff',0,1)))}
// ---- off button ----
{const g=part(4,'Off button',V(rowX(21),0,16)),x=rowX(21);box(g,6,6,3.6,'#2b2e34',x,0,TOP+.3);cyl(g,1.75,1.6,'#d8480f',x,0,TOP+3.9);for(const r of [20,22])for(const c of 'ef')box(g,.7,Math.abs(COL[c])-2.6,.5,METAL,rowX(r),(COL[c]+Math.sign(COL[c])*2.6)/2,TOP+.4)}
// ---- knob ----
{const g=part(5,'Knob (potentiometer)',V(rowX(27),8.9,19)),x=rowX(27);cyl(g,5,4.5,'#22262c',x,8.9,TOP+.8);cyl(g,3.6,3.2,'#f1f1ee',x,8.9,TOP+5.3);box(g,5,.8,.4,'#444',x,8.9,TOP+8.4);for(const [r,c] of [[26,'d'],[28,'d'],[27,'b']])cyl(g,.4,2,METAL,rowX(r),COL[c],TOP-.4)}
// ---- small board on its blue board, with the LCD ----
{const g=part(6,'Small breadboard (stays on the blue board)',V(SX-14,SY+12,STOP));box(g,68.6,53.4,1.6,'#17408f',SX+5,SY,8);box(g,46,35.5,8.5,'#f7f7f4',SX,SY,9.6);
 for(const y of [22.5,-22.5])box(g,42,2.5,8.5,'#17191d',SX+6,SY+y,9.6);for(const [x,y] of [[-22,22],[-22,-22],[26,0]])cyl(g,.6,8,METAL,SX+5+x,SY+y,0);box(g,6,6,4,'#26292f',SX+34,SY+16,9.6);
 print(g,46,35.5,SX,SY,STOP,(t,r)=>{r(0,0,30,2.4,'#dcdcd6');for(let n=1;n<=17;n++){for(const s of [1,-1])for(let l=0;l<5;l++)r((n-9)*P,s*(3.81+l*P),1.05,1.05,'#3a3f45');if(n<17)t(String(n),(n-9)*P,-1.9,1.6,'#c2410c',0,1)}})}
{const g=part(6,'LCD screen',V(SX+20,SY-30,28)),lx=smallX(1)-8+40,ly=SY-13.97-16;box(g,80,36,1.6,'#1a6b3c',lx,ly,STOP+2.5);box(g,71.5,24.5,6.5,'#15171a',lx,ly-1,STOP+4.1);box(g,16*P,2.5,2.5,'#1a1a1a',smallX(8.5),SY-13.97,STOP);
 for(let n=1;n<=16;n++)cyl(g,.75,.5,METAL,smallX(n),SY-13.97,STOP+4.1);
 print(g,64.5,16,lx,ly-1,STOP+10.6,(t,r)=>{['CAS: NO ALERTS','YOU ARE FLYING'].forEach((s,i)=>[...s].forEach((c,j)=>t(c,-28+j*3.73,3.4-i*6.8,5,'#f4f8ff')))},'#1c3fae');
 print(g,46,3,smallX(8.5),SY-13.97-2.9,STOP+4.1,t=>{for(let n=1;n<=16;n++)t(String(n),(n-8.5)*P,0,1.6,'#fff',0,1)})}
// ---- cables and wires ----
const wires=[];
const tube=(g,pts,r,m)=>{const c=new THREE.CatmullRomCurve3(pts);const o=new THREE.Mesh(new THREE.TubeGeometry(c,64,r,10),m);o.castShadow=true;g.add(o);return c};
WIRES.forEach((w,i)=>{const [step,name,a,b,col,ks=[]]=w,g=new THREE.Group(),m=mat(col,{roughness:.45}),A=at(a,ks[0]),B=at(b,ks[1]),joy=a.startsWith('JOY'),L=A.distanceTo(B),up=13+Math.min(26,L*.17)+(i%4)*2.6;
 const end=p=>{box(g,2.3,2.3,9,mat('#1b1d21'),p.x,p.y,p.z+.6);cyl(g,.32,1.6,METAL,p.x,p.y,p.z-.8)};let pts;
 if(joy){box(g,12,2.3,2.3,mat('#1b1d21'),A.x+4,A.y,A.z-.85);pts=[V(A.x+9,A.y,A.z+.3),V(A.x+15,A.y,A.z+1)]}else{end(A);pts=[V(A.x,A.y,A.z+8),V(A.x,A.y,A.z+13)]}
 end(B);pts.push(V(0,0,0).lerpVectors(A,B,.3).setZ(TOP+up),V(0,0,0).lerpVectors(A,B,.7).setZ(TOP+up),V(B.x,B.y,B.z+13),V(B.x,B.y,B.z+8));
 const c=tube(g,pts,.78,m);g.userData={i,step,name,a,b,col,mid:c.getPoint(.5),mats:[m]};scene.add(g);wires.push(g)});
{const g=part(6,'220 resistor',null),a=at(RESISTOR[2]),b=at(RESISTOR[3],RESISTOR[4]),d=V(0,0,0).subVectors(b,a),mid=V(0,0,0).lerpVectors(a,b,.5).setZ(TOP+4);g.userData.tip=mid.clone().add(V(0,0,3));tube(g,[a,V(a.x,a.y,TOP+3),V(0,0,0).lerpVectors(a,b,.18).setZ(TOP+4),V(0,0,0).lerpVectors(a,b,.82).setZ(TOP+4),V(b.x,b.y,TOP+3),b],.3,METAL);
 const h=new THREE.Group();h.position.copy(mid);h.rotation.z=Math.atan2(d.y,d.x);g.add(h);const y=(r,l,c,x)=>{const o=add(h,new THREE.CylinderGeometry(r,r,l,20),mat(c),x);o.rotation.z=Math.PI/2};y(1.2,6.3,'#6fb3dc',0);[['#c22',-2.4],['#c22',-1.3],['#111',-.2],['#111',.9],['#7a4a21',2.4]].forEach(([c,x])=>y(1.27,.5,c,x))}
{const g=part(8,'Active buzzer',V(rowX(25.5),at('g24').y,TOP+15)),y=at('g24').y;for(const h of ['g24','g27'])cyl(g,.35,8,METAL,at(h).x,at(h).y,TOP);cyl(g,6,9.5,mat('#1b1d21'),rowX(25.5),y,TOP+6.5);cyl(g,1.2,.4,mat('#777'),rowX(25.5),y,TOP+11.4);print(g,4,4,rowX(25.5)+(at('g24').x-rowX(25.5))*.8,y,TOP+11.5,t=>t('+',0,0,3.4,'#fff'))}
{const g=part(9,'USB cable to the Pi',V(66,1.27,TOP+9));box(g,17,10,7,mat('#4f86d6',{transparent:true,opacity:.85}),rowX(8)+33,1.27,TOP+2.6);tube(g,[V(60,1.27,TOP+6),V(80,1.27,TOP+6),V(110,8,4),V(150,40,3)],2,mat('#4f86d6'))}

// ---- the steps ----
const nice=h=>{const s={'F+':'far <b>red +</b> strip','F-':'far <b>blue –</b> strip','N+':'near <b>red +</b> strip','N-':'near <b>blue –</b> strip'};if(s[h])return s[h];if(h.startsWith('JOY'))return 'joystick <b>'+h.slice(4)+'</b>';if(h[0]==='S')return 'behind <b>LCD pin '+h.slice(1)+'</b>';return 'hole <b>'+h+'</b>'};
const STEPS=[['Press in the Nano','Unplug its USB cable first. Turn the long board so <b>row 1 is on your right</b> and row <b>a</b> is far from you, like here. Put the <b>USB end at row 1</b>, one row of pins in <b>column c</b> and the other in <b>column g</b>, rows 1 to 15. Press evenly on both ends.'],
['Power','These four wires feed all the strips. Far strips are beside row a, near strips beside row j. Any free hole in the right strip is fine. Wire colours do not matter, but red for 5V and black for GND helps.'],['Joystick','Use wires with a <b>socket on one end</b>. The socket goes on the joystick pin.'],
['Off button','Press it in across the middle gap: legs in <b>e20, f20, e22, f22</b>. If it is hard to push in, turn it a quarter turn.'],
['Knob','Three legs in three different rows: <b>26, 27, 28</b>. The middle leg is in row 27.'],
['LCD: power','Push the LCD pins into the <b>outer line</b> of the small board, pin 1 on the left. The last hole on the right stays empty. Wires go in the holes <b>behind</b> the pins, on the same side of the gap. The resistor goes from <b>j17</b> to the near <b>red +</b> strip.'],
['LCD: data','Six wires to the Nano. LCD pins 7, 8, 9 and 10 stay <b>empty</b>.'],['Buzzer','Use the <b>active</b> buzzer: black, closed underneath, often with a white sticker. The <b>long leg</b> (+) goes in <b>g24</b>, the short leg in <b>g27</b>. If you see a green board underneath, it is the other (passive) one.'],['Check, then USB','Send Claude a photo from straight above. Plug in the USB cable only after it is checked.']];
let step=1,pick=null,names=false,ghost=true;
const tags=parts.map(p=>{const e=document.createElement('div');e.className='tag';e.textContent=p.userData.name;$('view').append(e);return e});const wt=document.createElement('div');wt.className='tag wire';$('view').append(wt);
const draw=()=>{$('num').textContent=`Step ${step} of ${STEPS.length}`;$('title').textContent=STEPS[step-1][0];$('text').innerHTML=STEPS[step-1][1];$('back').disabled=step===1;$('next').disabled=step===STEPS.length;
 const l=$('list');l.textContent='';wires.filter(w=>step===9||w.userData.step===step).forEach(w=>{const b=document.createElement('button'),d=w.userData;b.className=pick===w?'on':'';b.innerHTML=`<i style="background:${d.col}"></i><span><b>${d.name}</b><br>${nice(d.a)} &rarr; ${nice(d.b)}</span>`;b.onclick=()=>{pick=pick===w?null:w;draw()};l.append(b)});
 parts.forEach(p=>p.visible=p.userData.step<=step);wires.forEach(w=>{const d=w.userData;w.visible=d.step<=step;const dim=pick?pick!==w:(ghost&&step<9&&d.step<step);w.traverse(o=>{if(o.isMesh){o.material.transparent=dim;o.material.opacity=dim?.13:1;o.castShadow=!dim;o.material.depthWrite=!dim}});d.mats[0].emissive.set(pick===w?d.col:'#000');d.mats[0].emissiveIntensity=.45});
 $('names').className=names?'on':'';$('ghost').className=ghost?'on':''};
const VIEWS={angle:[[-14,-215,190],[-12,-33,4]],top:[[-12,-34,290],[-12,-33,5]],nano:[[34,-75,105],[14,-4,9]],lcd:[[14,-125,110],[16,-55,14]],joy:[[-80,-150,110],[-55,-25,8]]};let fly=null;
const go=(v,now)=>{const [p,t]=VIEWS[v];const k=cam.aspect<1?1.75:cam.aspect<1.5?1.2:1,T=V(...t),Q=V(...p).sub(T).multiplyScalar(k).add(T);if(now){cam.position.copy(Q);orb.target.copy(T)}else fly={k:0,a:cam.position.clone(),b:orb.target.clone(),Q,T}};
document.querySelectorAll('[data-view]').forEach(b=>b.onclick=()=>go(b.dataset.view));const move=n=>{step=Math.max(1,Math.min(9,step+n));pick=null;draw()};$('back').onclick=()=>move(-1);$('next').onclick=()=>move(1);$('names').onclick=()=>{names=!names;draw()};$('ghost').onclick=()=>{ghost=!ghost;draw()};
let down;gl.domElement.addEventListener('pointerdown',e=>{down=[e.clientX,e.clientY];fly=null});gl.domElement.addEventListener('wheel',()=>fly=null,{passive:true});const ray=new THREE.Raycaster();
gl.domElement.addEventListener('pointerup',e=>{if(!down||Math.hypot(e.clientX-down[0],e.clientY-down[1])>6)return;const r=gl.domElement.getBoundingClientRect();ray.setFromCamera(new THREE.Vector2((e.clientX-r.left)/r.width*2-1,1-(e.clientY-r.top)/r.height*2),cam);const h=ray.intersectObjects(wires.filter(w=>w.visible),true)[0];pick=h?h.object.parent:null;draw()});
const size=()=>{const w=$('view').clientWidth,h=$('view').clientHeight;gl.setPixelRatio(Math.min(devicePixelRatio,2));gl.setSize(w,h);cam.aspect=w/h;cam.updateProjectionMatrix()};addEventListener('resize',size);size();
const q=new URLSearchParams(location.hash.slice(1));if(q.has('step'))step=+q.get('step');if(q.has('names'))names=true;if(q.has('pick'))pick=wires[+q.get('pick')];go(q.get('view')||'angle',true);draw();
const put=(e,p,on)=>{const v=p.clone().project(cam);on=on&&v.z<1;e.style.display=on?'block':'none';if(on)e.style.transform=`translate(${(v.x+1)/2*$('view').clientWidth}px,${(1-v.y)/2*$('view').clientHeight}px) translate(-50%,-120%)`};
let last=0;gl.setAnimationLoop(t=>{const dt=Math.min(.05,(t-last)/1e3);last=t;if(fly){fly.k=Math.min(1,fly.k+dt*1.7);const e=1-(1-fly.k)**3;cam.position.lerpVectors(fly.a,fly.Q,e);orb.target.lerpVectors(fly.b,fly.T,e);if(fly.k===1)fly=null}
 orb.update();parts.forEach((p,i)=>put(tags[i],p.userData.tip,(names||p.userData.step===step)&&p.visible&&!pick));if(pick){wt.innerHTML=nice(pick.userData.a)+' &rarr; '+nice(pick.userData.b);put(wt,pick.userData.mid,true)}else wt.style.display='none';gl.render(scene,cam)});
