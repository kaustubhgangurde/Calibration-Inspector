"use strict";
/* Processing settings. These are algorithm parameters, not robot geometry. */
const CFG={floorRadius:4,camRadius:3.5,fit:0.03,band:0.03,crop:0.3,full:0.5,wallLo:0.15,wallHi:1.8,pair:0.05,minFrames:3,maxFrames:5,gap:0.5};
const sub=(a,b)=>[a[0]-b[0],a[1]-b[1],a[2]-b[2]],dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
const median=v=>{const s=[...v].sort((a,b)=>a-b),m=s.length>>1;return s.length%2?s[m]:(s[m-1]+s[m])/2;};
const pct=(s,p)=>{const k=(s.length-1)*p/100,i=Math.floor(k);return s[i]+(s[Math.min(i+1,s.length-1)]-s[i])*(k-i);};
const deg=c=>Math.acos(Math.min(1,Math.abs(c)))*180/Math.PI;
/* ---- transform tree: any root, any frame names; invalid data is reported, not skipped ---- */
function quat(q,t){const{x,y,z,w}=q;return{R:[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w),2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w),2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)],t:[t.x,t.y,t.z]};}
const rot=(R,p)=>[R[0]*p[0]+R[1]*p[1]+R[2]*p[2],R[3]*p[0]+R[4]*p[1]+R[5]*p[2],R[6]*p[0]+R[7]*p[1]+R[8]*p[2]];
function addTf(tf,t){const q=t.transform.rotation,p=t.transform.translation,n=Math.hypot(q.x,q.y,q.z,q.w),ok=[q.x,q.y,q.z,q.w,p.x,p.y,p.z].every(Number.isFinite)&&Math.abs(n-1)<0.01;
  tf.set(t.child_frame_id,ok?{parent:t.header.frame_id,...quat(q,p)}:{parent:t.header.frame_id,bad:`invalid transform (rotation length ${n.toFixed(3)} or non-finite values)`});}
function rootOf(tf){const parents=new Set([...tf.values()].map(v=>v.parent)),roots=[...parents].filter(f=>!tf.has(f));
  return roots.length===1?{root:roots[0]}:{error:roots.length?`the transform tree is not connected: several roots (${roots.join(", ")}), so a transform is missing`:"no transforms received"};}
function chain(tf,frame){const r=rootOf(tf);if(r.error)return r;const steps=[];
  for(let f=frame;f!==r.root;){const s=tf.get(f);if(!s)return{error:`no transform for frame "${f}" (needed to reach "${r.root}")`};
    if(s.bad)return{error:`frame "${f}": ${s.bad}`};if(steps.length>30)return{error:"transform tree has a loop"};steps.push(s);f=s.parent;}
  return{move:p=>steps.reduce((q,s)=>{const o=rot(s.R,q);return[o[0]+s.t[0],o[1]+s.t[1],o[2]+s.t[2]];},p),root:r.root};}
function points(msg,tf){const c=chain(tf,msg.header.frame_id);if(c.error)return c;
  const f=n=>(msg.fields||[]).find(x=>x.name===n&&x.datatype===7);if(!f("x")||!f("y")||!f("z"))return{error:"cloud has no float32 x, y, z fields"};
  const need=(msg.width||0)*(msg.height||1)*msg.point_step;if(!msg.point_step||msg.data.byteLength<need)return{error:"point cloud data is shorter than its header says (truncated or corrupt)"};
  const d=new DataView(msg.data.buffer,msg.data.byteOffset,msg.data.byteLength),ox=f("x").offset,oy=f("y").offset,oz=f("z").offset,le=!msg.is_bigendian,out=[];
  for(let i=0;i+msg.point_step<=msg.data.byteLength;i+=msg.point_step){const p=[d.getFloat32(i+ox,le),d.getFloat32(i+oy,le),d.getFloat32(i+oz,le)];
    if(p.every(Number.isFinite)&&Math.hypot(...p)>0.05)out.push(c.move(p));}
  return out.length<1000?{error:"fewer than 1000 valid points"}:{pts:out,root:c.root};}
/* ---- plane fitting (unchanged logic) ---- */
function smallestAxis(P){const c=[0,0,0];for(const p of P)for(let k=0;k<3;k++)c[k]+=p[k]/P.length;
  const A=[[0,0,0],[0,0,0],[0,0,0]],V=[[1,0,0],[0,1,0],[0,0,1]];
  for(const p of P){const q=sub(p,c);for(let i=0;i<3;i++)for(let j=0;j<3;j++)A[i][j]+=q[i]*q[j];}
  for(let s=0;s<30;s++)for(const[i,j]of[[0,1],[0,2],[1,2]]){if(Math.abs(A[i][j])<1e-12)continue;
    const th=0.5*Math.atan2(2*A[i][j],A[j][j]-A[i][i]),co=Math.cos(th),si=Math.sin(th);
    for(const M of[A,V])for(let k=0;k<3;k++){const a=M[k][i],b=M[k][j];M[k][i]=co*a-si*b;M[k][j]=si*a+co*b;}
    for(let k=0;k<3;k++){const a=A[i][k],b=A[j][k];A[i][k]=co*a-si*b;A[j][k]=si*a+co*b;}}
  const m=[0,1,2].reduce((x,y)=>A[y][y]<A[x][x]?y:x);return{n:[V[0][m],V[1][m],V[2][m]],a:c};}
function plane(P,up){if(P.length<100)return null;let seed=1;const rnd=n=>{seed=(seed*48271)%2147483647;return seed%n;};
  const S=P.length<=6000?P:Array.from({length:6000},()=>P[rnd(P.length)]);let best=null,count=0;
  for(let it=0;it<400;it++){const a=S[rnd(S.length)],u=sub(S[rnd(S.length)],a),v=sub(S[rnd(S.length)],a);
    let n=[u[1]*v[2]-u[2]*v[1],u[2]*v[0]-u[0]*v[2],u[0]*v[1]-u[1]*v[0]];const L=Math.hypot(...n);if(L<1e-9)continue;n=n.map(x=>x/L);
    if(up?Math.abs(n[2])<0.85:Math.abs(n[2])>0.2)continue;
    let k=0;for(const p of S)if(Math.abs(dot(sub(p,a),n))<CFG.fit)k++;if(k>count){count=k;best={n,a};}}
  if(!best)return null;let{n,a}=best;const near=p=>Math.abs(dot(sub(p,a),n))<CFG.fit;
  for(let r=0;r<3;r++){const I=P.filter(near);if(I.length<100)return null;({n,a}=smallestAxis(I));}
  if(up?n[2]<0:dot(n,a)>0)n=n.map(x=>-x);
  const inl=[],rest=[];for(const p of P)(near(p)?inl:rest).push(p);return{n,a,inl,rest};}
/* ---- reference (floor and walls come only from the selected reference LiDAR) ---- */
function reference(L){const near=L.filter(p=>Math.hypot(p[0],p[1])<CFG.floorRadius);if(near.length<1000)return{fail:"reference LiDAR has too few points near the robot"};
  const z=near.map(p=>p[2]).sort((a,b)=>a-b),lo=pct(z,5);
  const g=plane(near.filter(p=>p[2]<lo+0.5),true);if(!g)return{fail:"no floor found in the reference LiDAR cloud"};
  const h=p=>dot(sub(p,g.a),g.n);let rest=near.filter(p=>h(p)>CFG.wallLo&&h(p)<CFG.wallHi);const walls=[];
  for(let i=0;i<5&&rest.length>=200;i++){const w=plane(rest,false);if(!w)break;walls.push(w);rest=w.rest;}
  const fz=median(g.inl.map(p=>p[2]));
  return{n:[0,0,1],a:[0,0,fz],lidarFloorZ:fz,tilt:deg(g.n[2]),walls,lid:Float32Array.from(L.filter((p,i)=>i%3===0&&Math.hypot(p[0],p[1])<6).flatMap(p=>p))};}
function overlap(I,w){const L=Math.hypot(w.n[0],w.n[1]),t=[-w.n[1]/L,w.n[0]/L,0],bin=p=>Math.floor(dot(sub(p,w.a),t)/0.1);
  const cam=new Map();for(const p of I)cam.set(bin(p),(cam.get(bin(p))||0)+1);
  const lid=new Set(w.inl.map(bin)),bins=[...cam.keys()].filter(b=>cam.get(b)>=20),shared=new Set(bins.filter(b=>lid.has(b)));
  if(shared.size<5||shared.size<0.6*bins.length)return null;
  const S=I.filter(p=>shared.has(bin(p))),z=S.map(p=>p[2]).sort((a,b)=>a-b),lz=w.inl.filter(p=>shared.has(bin(p))).map(p=>p[2]);
  const lo=Math.max(pct(z,2),lz.reduce((a,b)=>Math.min(a,b))),hi=Math.min(pct(z,98),lz.reduce((a,b)=>Math.max(a,b)));
  return hi-lo<0.3?null:S.filter(p=>p[2]>=lo&&p[2]<=hi);}
function score(C,ref){const h=p=>dot(sub(p,ref.a),ref.n);
  const f=plane(C.filter(p=>Math.hypot(p[0],p[1])<CFG.camRadius&&Math.abs(h(p))<CFG.full),true);
  if(!f||f.inl.length<5000)return{fail:"no floor found in this camera cloud (needs 5000 floor points near the robot)"};
  const band=ref.band??CFG.band,hs=f.inl.map(h),n=hs.length;
  let g=0,r=0,b=0;for(const x of hs){if(x>band)r++;else if(x<-band)b++;else g++;}
  const out={n,g,r,b,angle:deg(dot(f.n,ref.n)),height:median(hs)*1000,walls:[]};
  let rest=C.filter(p=>Math.abs(dot(sub(p,f.a),f.n))>CFG.fit&&h(p)>CFG.wallLo);
  for(let i=0;i<2;i++){const w=plane(rest,false);if(!w||w.inl.length<5000)break;rest=w.rest;let best=null;
    for(const r of ref.walls){const angle=deg(dot(w.n,r.n)),S=angle<20?overlap(w.inl,r):null;if(!S||S.length<2000)continue;
      const off=median(S.map(p=>dot(sub(p,r.a),r.n)));
      if(Math.abs(off)<0.4&&(!best||Math.abs(off)*1000<Math.abs(best.off)))best={angle,off:off*1000,n:r.n,d:dot(r.a,r.n),ref:r};}
    if(best){const d=out.walls.findIndex(x=>x.ref===best.ref);if(d<0)out.walls.push(best);else if(Math.abs(best.off)<Math.abs(out.walls[d].off))out.walls[d]=best;}}
  const keep=[];for(let i=0;i<C.length;i+=4){const v=h(C[i]);if(Math.abs(v)<CFG.full)keep.push(C[i][0],C[i][1],C[i][2],v);}
  out.draw={cam:Float32Array.from(keep),lid:ref.lid,band};out.band=band;return out;}
function summarizeWalls(S){if(S.length<CFG.minFrames)return{walls:[],both:false};const groups=[];
  S.forEach((s,si)=>{for(const w of s.walls){const g=groups.find(g=>dot(g.n,w.n)>0.985&&Math.abs(g.d-w.d)<0.15);if(!g)groups.push({n:w.n,d:w.d,v:[{...w,si}]});else if(!g.v.some(x=>x.si===si))g.v.push({...w,si});}});
  const walls=groups.filter(g=>g.v.length>=CFG.minFrames);
  return{walls:walls.map(g=>({angle:median(g.v.map(w=>w.angle)),off:median(g.v.map(w=>w.off))})),both:walls.some(a=>walls.some(b=>Math.abs(dot(a.n,b.n))<0.7))};}
/* ---- robot identification: model code + unit id parsed from the topic namespace ----
   Expected namespace convention: /<MODEL><UNIT>/... where MODEL is two letters
   followed by 2-3 digits (e.g. /AB123XYZ9/camera/points -> model "AB123", unit "XYZ9").
   MODEL_CONFIG optionally maps a model code to its base-link height above ground
   (metres), so ground z defaults to -baseLinkHeight. It ships empty: add your own
   robot, e.g.  AB123:{config:"AB123_example",baseLinkHeight:0.10}
   Models not listed here simply require entering the ground z manually in the panel. */
const MODEL_CONFIG={};
const NAMESPACE=/^([A-Z]{2}\d{2,3})([A-Z0-9]{3,})$/,PC2="sensor_msgs/msg/PointCloud2";
function identify(topicNames){const count={};for(const t of topicNames){const seg=t.split("/")[1];if(seg&&NAMESPACE.test(seg))count[seg]=(count[seg]||0)+1;}
  const found=Object.keys(count);
  if(!found.length)return{problem:"Robot not identified: no topic namespace follows the /<MODEL><UNIT>/... convention (e.g. /AB123XYZ9/...)."};
  if(found.length>1)return{problem:`Robot ambiguous: namespaces ${found.join(", ")}.`};
  const m=NAMESPACE.exec(found[0]),cfg=MODEL_CONFIG[m[1]]||null;
  return{model:m[1],id:m[2],config:cfg&&cfg.config,baseLinkHeight:cfg?cfg.baseLinkHeight:null};}
/* ---- alignment status: green share of the pooled floor points (thresholds as specified; not validated acceptance limits) ---- */
function statusOf(greenPct){return greenPct>90?"Excellent alignment":greenPct>80?"Good alignment":greenPct>=60?"Partial alignment":greenPct>=40?"Poor alignment":"Misaligned";}
function direction(redPct,bluePct){if(redPct+bluePct<1)return"";return redPct>=2*bluePct?"mostly above the ground plane":bluePct>=2*redPct?"mostly below the ground plane":"above and below the ground plane";}
function pool(S,minFrames=CFG.minFrames){const N=S.reduce((a,s)=>a+s.n,0);if(S.length<minFrames||N===0)return{frames:S.length,N};
  const sum=k=>S.reduce((a,s)=>a+s[k],0),g=100*sum("g")/N,r=100*sum("r")/N,b=100*sum("b")/N;
  /* per-frame uncertainty: how much individual frames agree with the pooled score */
  const perFrame=S.map(s=>100*s.g/s.n),mean=perFrame.reduce((a,x)=>a+x,0)/perFrame.length;
  const spread={perFrame,min:Math.min(...perFrame),max:Math.max(...perFrame),
    stddev:Math.sqrt(perFrame.reduce((a,x)=>a+(x-mean)**2,0)/perFrame.length)};
  spread.range=spread.max-spread.min;spread.unstable=spread.range>15;
  return{frames:S.length,N,g,r,b,status:statusOf(g),direction:direction(r,b),angle:median(S.map(s=>s.angle)),height:median(S.map(s=>s.height)),spread};}
const BADGE={"Excellent alignment":"#15803d","Good alignment":"#4d7c0f","Partial alignment":"#a16207","Poor alignment":"#c2410c","Misaligned":"#b91c1c","Insufficient data":"#6b7280"};
const COL={green:"#22c55e",red:"#ef4444",blue:"#3b82f6",lidar:"#a78bfa"};
/* ---- orbit view: Top/Side/3D are preset angles; dragging orbits freely from any of them ---- */
const VIEW_PRESETS={top:{az:0,elev:Math.PI/2},side:{az:Math.PI/2,elev:0},"3d":{az:0.6,elev:0.8}};
const clampPitch=e=>Math.max(-1.55,Math.min(1.55,e));
/* yaw (az) about +Z, then pitch (elev): returns screen offsets in metres, +x right, +y down */
function projectPoint(x,y,z,az,elev){const ca=Math.cos(az),sa=Math.sin(az),ce=Math.cos(elev),se=Math.sin(elev);
  const x2=x*ca-y*sa,y2=x*sa+y*ca;return[-y2,-(x2*se+z*ce)];}
const looksLikeCamera=(topic,frame)=>/camera|stereo|depth|optical/i.test(topic+" "+frame);
const labelOf=f=>f.replace(/(_depth)?(_optical)?_frame$/,"")||f;
const stamp=m=>m.header.stamp.sec+(m.header.stamp.nsec??m.header.stamp.nanosec??0)*1e-9;
function closest(msgs,t){let best=null,gap=Infinity;for(const m of msgs){const d=Math.abs(stamp(m)-t);if(d<gap){gap=d;best=m;}}return{msg:gap<=CFG.pair?best:null,gap};}
/* ---- physical sensors: decoder copies and extra clouds of one camera are one device ---- */
const baseTopic=t=>t.replace(/\/cloudini$/,"");
const deviceOf=f=>f.replace(/(_(depth|color|rgb|ir|infra\d?))?(_optical)?_frame$/,"")||f;
function physical(list,camera){const g=new Map();for(const s of list){const k=camera&&s.frame?deviceOf(s.frame):baseTopic(s.topic);(g.get(k)||g.set(k,[]).get(k)).push(s);}
  return[...g.values()].map(v=>{v.sort((a,b)=>!!b.frame-!!a.frame||!!a.converted-!!b.converted||a.topic.length-b.topic.length);v[0].also=v.slice(1).map(x=>x.topic);return v[0];});}
/* ---- stationary-frame selection (v0.8.0) ----
   Cleaning snapshots are mostly robot motion: moving frames smear floor points
   and tilt the ground plane, so only stationary frames are scored. Signals in
   priority order: odometry twist, dynamic TF pose speed, LaserScan stability.
   A motion timeline is {odom:[],tf:[],scan:[]} of samples {t,stationary};
   classifyMotion() decides for one camera timestamp. No signal at all means
   "unknown" and the caller falls back to scoring with a warning. */
const MOTION={linMax:0.02,angMax:0.02,scanMedianMax:0.015,scanFracMax:0.10,window:0.25,near:0.6};
const yawOf=q=>Math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));
const angDiff=(a,b)=>{let d=a-b;while(d>Math.PI)d-=2*Math.PI;while(d<-Math.PI)d+=2*Math.PI;return d;};
/* nav_msgs/Odometry -> {t,speed,angSpeed,stationary} (null if malformed) */
function odomMotion(msg){try{const tw=msg.twist.twist,l=tw.linear,a=tw.angular;
  const speed=Math.hypot(l.x||0,l.y||0),angSpeed=Math.abs(a.z||0);
  if(![speed,angSpeed].every(Number.isFinite))return null;
  return{t:stamp(msg),speed,angSpeed,stationary:speed<MOTION.linMax&&angSpeed<MOTION.angMax};}catch(e){return null;}}
/* pose samples {t,x,y,yaw} (dynamic TF) -> speed between consecutive poses */
function poseMotion(prev,cur){const dt=cur.t-prev.t;if(!(dt>0.01&&dt<2))return null;
  const speed=Math.hypot(cur.x-prev.x,cur.y-prev.y)/dt,angSpeed=Math.abs(angDiff(cur.yaw,prev.yaw))/dt;
  if(![speed,angSpeed].every(Number.isFinite))return null;
  return{t:cur.t,speed,angSpeed,stationary:speed<MOTION.linMax&&angSpeed<MOTION.angMax};}
/* LaserScan stability: median |range change| over beams valid in both scans.
   A stationary robot sees ~mm changes; driving shifts most beams by cm. */
function scanStability(prev,cur){const a=prev.ranges||[],b=cur.ranges||[],n=Math.min(a.length,b.length);
  const lo=Math.max(prev.range_min||0,cur.range_min||0),hi=Math.min(prev.range_max||Infinity,cur.range_max||Infinity);
  const diffs=[];let moved=0;
  for(let i=0;i<n;i++){const x=a[i],y=b[i];
    if(Number.isFinite(x)&&Number.isFinite(y)&&x>=lo&&x<=hi&&y>=lo&&y<=hi){const d=Math.abs(y-x);diffs.push(d);if(d>0.05)moved++;}}
  if(diffs.length<30)return null;
  const medianDiff=median(diffs),fracMoved=moved/diffs.length;
  return{t:stamp(cur),valid:diffs.length,medianDiff,fracMoved,
    stationary:medianDiff<=MOTION.scanMedianMax&&fracMoved<=MOTION.scanFracMax};}
/* Decide stationary/moving/unknown at time t from the best available signal.
   Any moving sample inside +-window makes the frame moving (the robot must be
   still for the whole capture, not just at one instant). */
function classifyMotion(t,tl){for(const src of["odom","tf","scan"]){const S=(tl&&tl[src])||[];
    if(!S.some(s=>Math.abs(s.t-t)<=MOTION.near))continue;
    const win=S.filter(s=>Math.abs(s.t-t)<=MOTION.window);
    if(!win.length){const near=S.reduce((a,s)=>Math.abs(s.t-t)<Math.abs(a.t-t)?s:a);
      return{state:near.stationary?"stationary":"moving",source:src};}
    return{state:win.every(s=>s.stationary)?"stationary":"moving",source:src};}
  return{state:"unknown",source:null};}
const selectStationaryFrames=(times,tl)=>times.filter(t=>classifyMotion(t,tl).state==="stationary");
const motionSourceOf=tl=>["odom","tf","scan"].find(s=>tl&&tl[s]&&tl[s].length)||null;
/* ---- GUI theme: neutral translucents adapt to Foxglove light/dark panels ---- */
const STYLE=`.ci{--ci-accent:#38bdf8;--ci-border:rgba(128,128,128,.28);--ci-card:rgba(128,128,128,.07);
--ci-card-hover:rgba(128,128,128,.13);--ci-muted:rgba(128,128,128,.95);--ci-warn-bg:rgba(245,158,11,.14);
--ci-warn:#d97706;font:13px/1.45 system-ui,-apple-system,"Segoe UI",sans-serif}
.ci select,.ci input,.ci button{font:inherit;color:inherit;background:rgba(128,128,128,.12);
border:1px solid var(--ci-border);border-radius:6px;padding:3px 8px;max-width:100%}
.ci select option{color:#111;background:#fff}
.ci button{cursor:pointer;transition:border-color .15s,background .15s}
.ci button:hover{border-color:var(--ci-accent)}
.ci select:focus,.ci input:focus,.ci button:focus-visible{outline:2px solid var(--ci-accent);outline-offset:1px}
.ci summary{font-weight:600;cursor:pointer;padding:2px 0}
.ci table{display:block;overflow-x:auto;border-collapse:collapse}
.ci th{opacity:.65;font-weight:600;white-space:nowrap;text-align:left}
.ci td,.ci th{padding:3px 8px;border-bottom:1px solid rgba(128,128,128,.18)}
.ci .ci-card{transition:border-color .15s,background .15s,box-shadow .15s}
.ci .ci-card:hover{background:var(--ci-card-hover)}
@media (prefers-reduced-motion:reduce){.ci *{transition:none!important}}
/* Layout: panel fills its height; header/cards/toolbar fixed, canvas takes the rest.
   Nothing scrolls except Engineering details (internally, when open). */
.ci{display:flex;flex-direction:column;gap:6px;height:100%;overflow:hidden;box-sizing:border-box}
.ci-header,.ci-cards,.ci-toolbar,.ci-footer{flex:none}
.ci-viz{flex:1 1 auto;min-height:0;position:relative}
.ci-viz canvas{position:absolute;inset:0;width:100%;height:100%}
.ci-details{flex:0 1 auto;min-height:30px;max-height:38%;overflow:auto}
.ci-hint{position:absolute;left:10px;bottom:8px;font-size:11px;color:rgba(230,237,243,.65);
background:rgba(11,15,20,.55);padding:2px 8px;border-radius:999px;pointer-events:none}
/* Short panels (~<640px): compact everything so the canvas stays visible */
.ci-short{gap:4px;font-size:12px}
.ci-short .ci-header{padding:6px 10px!important}
.ci-short .ci-title{font-size:15px!important}
.ci-short .ci-subtitle,.ci-short .ci-sublabel,.ci-short .ci-footer{display:none}
.ci-short .ci-ctl{margin-top:5px!important;gap:10px!important}
.ci-short .ci-card{padding:7px 10px!important}
.ci-short .ci-num{font-size:26px!important}
.ci-short .ci-metrics{margin-top:6px!important;padding-top:6px!important;gap:4px 10px!important}
.ci-short .ci-toolbar{padding:4px 8px!important}
.ci-short .ci-details{max-height:32%}
.ci-tiny .ci-direction,.ci-tiny .ci-legend{display:none}`;
const PANEL="border:1px solid rgba(128,128,128,.28);border-radius:12px;padding:8px 12px;background:rgba(128,128,128,.07);box-shadow:0 1px 3px rgba(0,0,0,.12)";
const LABEL="font-size:11px;font-weight:600;letter-spacing:.06em;text-transform:uppercase;opacity:.65";
const WARN="display:flex;gap:8px;align-items:flex-start;background:rgba(245,158,11,.14);border:1px solid rgba(245,158,11,.45);border-radius:8px;padding:5px 9px;font-size:12px;margin-top:6px";
/* ---- panel ---- */
function initPanel(context){
  const el=context.panelElement,doc=el.ownerDocument,root=doc.createElement("div");
  root.style.cssText="padding:8px;height:100%";root.className="ci";
  const style=doc.createElement("style");style.textContent=STYLE;el.appendChild(style);el.appendChild(root);
  const saved=context.initialState||{};
  let tf=new Map(),sensors=new Map(),clouds=new Map(),roles=saved.roles||{},refChoice=saved.ref||null,groundZ=saved.groundZ??null,bandMm=saved.bandMm??30;
  let detailsOpen=false,topicKey="",lastTime=0,busy=false,names=[],samples=new Map(),fails=new Map(),waits=new Map(),selCam=null,frameIdx={},view="top",full=false,az=VIEW_PRESETS.top.az,elev=VIEW_PRESETS.top.elev,zoom=1,panX=0,panY=0,lastW=0,lastH=0;
  /* motion state: timelines per signal, per-camera frame accounting */
  let motion={odom:[],tf:[],scan:[]},motionTopics={odom:[],scan:[]},stats=new Map(),lastScan=new Map(),lastTfPose=new Map(),motionSeen=new Set(),waitTimer=null;
  const frameWall=new WeakMap(),seenMsgs=new WeakSet();
  const persist=()=>context.saveState&&context.saveState({roles,ref:refChoice,groundZ,bandMm});
  const applyPreset=v=>{az=VIEW_PRESETS[v].az;elev=VIEW_PRESETS[v].elev;};
  const resetResults=()=>{samples=new Map();fails=new Map();waits=new Map();frameIdx={};stats=new Map();};
  const resetAll=()=>{clouds=new Map();resetResults();baseRefCache=new WeakMap();
    motion={odom:[],tf:[],scan:[]};lastScan=new Map();lastTfPose=new Map();motionSeen=new Set();};
  const statOf=t=>{if(!stats.has(t))stats.set(t,{seen:0,moving:0,unknown:0});return stats.get(t);};
  const hasMotionSignal=()=>motionTopics.odom.length>0||motionTopics.scan.length>0||motion.tf.length>0;
  function addMotion(src,sample){if(!sample||!Number.isFinite(sample.t))return;
    const k=src+"@"+sample.t.toFixed(3);if(motionSeen.has(k))return;motionSeen.add(k);
    const S=motion[src];S.push(sample);if(S.length>600)S.splice(0,S.length-600);}
  const latestMotionT=()=>Math.max(0,...["odom","tf","scan"].map(s=>motion[s].length?motion[s][motion[s].length-1].t:0));
  /* provisional pool: 1-2 stationary frames still shown, clearly marked */
  const poolOf=c=>{const S=samples.get(c.topic)||[],p=pool(S);
    if(!p.status&&S.length>0&&(statOf(c.topic).moving>=5||statOf(c.topic).seen>=20)){
      const q=pool(S,1);q.provisional=true;return q;}return p;};
  let baseRefCache=new WeakMap();
  const roleOf=s=>roles[s.topic]||(looksLikeCamera(s.topic,s.frame||"")?"camera":"lidar");
  const withRole=r=>[...sensors.values()].filter(s=>roleOf(s)===r),cameras=()=>physical(withRole("camera"),true),lidars=()=>physical(withRole("lidar"),false);
  const nameOf=s=>s.frame?deviceOf(s.frame):s.topic.replace(/^\/[^/]+\//,"");
  const camName=s=>{const l=nameOf(s);return cameras().filter(c=>nameOf(c)===l).length>1?`${l} (${s.topic})`:l;};
  function currentReference(){const L=lidars();
    if(refChoice&&sensors.has(refChoice)&&roleOf(sensors.get(refChoice))==="lidar")return{s:sensors.get(refChoice),how:"selected"};
    return L.length===1?{s:L[0],how:"only LiDAR found"}:{s:null,n:L.length};}
  function groundPlane(){const id=identify(names);
    if(groundZ!==null)return{z:groundZ,src:"set manually",id};
    if(id.baseLinkHeight!==null)return{z:-id.baseLinkHeight,src:`-base-link height (${id.config})`,id};
    return{error:id.model?`No base-link height configured for model ${id.model}: enter the ground z manually.`:"Robot model unknown: enter the ground z manually.",id};}
  /* one projection serves Top, Side and 3D */
  function paint(cv,d){const g=cv.getContext("2d");g.fillStyle="#0b0f14";g.fillRect(0,0,cv.width,cv.height);if(!d)return;
    const se=Math.sin(elev),s=Math.min(cv.width,cv.height)/(5+2*Math.max(0,se))*zoom;
    const cx=cv.width/2+panX,cy=cv.height*(0.72-0.10*Math.max(0,se))+panY;
    const P=(x,y,z)=>{const q=projectPoint(x,y,z,az,elev);return[cx+q[0]*s,cy+q[1]*s];};
    g.fillStyle=COL.lidar;for(let i=0;i<d.lid.length;i+=3){const[u,v]=P(d.lid[i],d.lid[i+1],d.lid[i+2]);g.fillRect(u,v,1.5,1.5);}
    const lim=full?CFG.full:CFG.crop,band=d.band;   // same band as the counts on the cards
    for(let i=0;i<d.cam.length;i+=4){const h=d.cam[i+3];if(Math.abs(h)>lim)continue;g.fillStyle=h>band?COL.red:h<-band?COL.blue:COL.green;
      const[u,v]=P(d.cam[i],d.cam[i+1],d.cam[i+2]);g.fillRect(u,v,2,2);}}
  const hx=(tag,css,text,parent)=>{const x=doc.createElement(tag);if(css)x.style.cssText=css;if(text!==undefined)x.textContent=text;if(parent)parent.appendChild(x);return x;};
  function downloadCsv(cams,pools,id){const esc=v=>`"${String(v??"").replace(/"/g,'""')}"`;
    const head=["timestamp","robot_model","robot_id","sensor","topic","frames","floor_points","green_pct","red_pct","blue_pct","per_frame_green_min_pct","per_frame_green_max_pct","per_frame_green_stddev","status","direction","floor_angle_deg","floor_height_mm","walls_matched","wall_offsets_mm","green_band_mm","stationary_frames","frames_seen","moving_frames_skipped","motion_source","provisional"];
    const rows=cams.map(c=>{const S=samples.get(c.topic)||[],p=pools[c.topic]||pool(S),w=summarizeWalls(S),st=statOf(c.topic);
      return[new Date().toISOString(),id.model||"",id.id||"",camName(c),c.topic,S.length,p.N||0,
        p.g===undefined?"":p.g.toFixed(1),p.g===undefined?"":p.r.toFixed(1),p.g===undefined?"":p.b.toFixed(1),
        p.spread?p.spread.min.toFixed(1):"",p.spread?p.spread.max.toFixed(1):"",p.spread?p.spread.stddev.toFixed(2):"",
        p.status||"Insufficient data",p.direction||"",p.angle===undefined?"":p.angle.toFixed(2),p.height===undefined?"":p.height.toFixed(0),
        w.walls.length,w.walls.map(x=>x.off.toFixed(0)).join(";"),bandMm,
        S.filter(x=>x.motion==="stationary").length,st.seen,st.moving,motionSourceOf(motion)||"none",p.provisional?"yes":"no"].map(esc).join(",");});
    const blob=new Blob([[head.join(","),...rows].join("\n")],{type:"text/csv"});
    const a=doc.createElement("a");a.href=URL.createObjectURL(blob);
    a.download=`calibration-inspector-${id.model||"robot"}${id.id?"-"+id.id:""}-${new Date().toISOString().slice(0,19).replace(/[:T]/g,"-")}.csv`;
    doc.body.appendChild(a);a.click();a.remove();setTimeout(()=>URL.revokeObjectURL(a.href),1000);}
  function draw(){try{drawPanel();}catch(e){root.textContent="";hx("p","color:#ef4444","Display error: "+e.message,root);}}
  function drawPanel(){root.textContent="";
    const H=root.clientHeight||720;root.className="ci"+(H<640?" ci-short":"")+(H<540?" ci-tiny":"");
    const id=identify(names),ref=currentReference(),gp=groundPlane(),cams=cameras();
    if(cams.length&&(!selCam||!cams.some(c=>c.topic===selCam)))selCam=cams[0].topic;
    const muted="opacity:.7",row="display:flex;gap:14px;flex-wrap:wrap;align-items:center;margin:3px 0";
    /* A. header: robot, overall summary, controls */
    const pools={};for(const c of cams)pools[c.topic]=poolOf(c);
    const scored=cams.filter(c=>pools[c.topic].status);
    const rank={"Excellent alignment":5,"Good alignment":4,"Partial alignment":3,"Poor alignment":2,"Misaligned":1};
    const worst=scored.length?scored.reduce((a,c)=>rank[pools[c.topic].status]<rank[pools[a.topic].status]?c:a):null;
    const A=hx("div",PANEL,undefined,root),no3d=!lidars().length;A.className="ci-header";
    const head=hx("div","display:flex;gap:10px;flex-wrap:wrap;align-items:center;justify-content:space-between",undefined,A);
    const titleBox=hx("div","min-width:0",undefined,head);
    hx("div","font-weight:700;font-size:16px;line-height:1.2",id.model?`${id.model}  ·  ${id.id}`:(id.problem||"Robot not identified"),titleBox).className="ci-title";
    hx("div","font-size:12px;"+muted,id.config?`Calibration Inspector · ${id.config} (assumed from model code)`:"Calibration Inspector",titleBox).className="ci-subtitle";
    if(worst){const wp=pools[worst.topic];
      const sum=hx("div","text-align:right",undefined,head);
      const badge=hx("span",`display:inline-block;padding:3px 12px;border-radius:999px;color:#fff;font-size:12px;font-weight:600;background:${BADGE[wp.status]||"#6b7280"}`,wp.status,sum);
      badge.title="Overall status = the worst-scoring camera. Thresholds are not yet validated acceptance limits.";
      hx("div","font-size:11px;margin-top:3px;"+muted,`${scored.length}/${cams.length} cameras scored · worst: ${camName(worst)} ${wp.g.toFixed(1)}% green${wp.provisional?" (provisional)":""}`,sum);}
    else if(cams.length)hx("span","display:inline-block;padding:3px 12px;border-radius:999px;color:#fff;font-size:12px;font-weight:600;background:#6b7280","Collecting frames…",head);
    const ctl=hx("div","display:flex;gap:14px;flex-wrap:wrap;align-items:flex-end;margin-top:8px",undefined,A);ctl.className="ci-ctl";
    const field=(label,tip)=>{const f=hx("label","display:flex;flex-direction:column;gap:3px;min-width:0",undefined,ctl);
      const l=hx("span",LABEL,label,f);if(tip)l.title=tip;return f;};
    const refField=field("Reference LiDAR","LiDAR used for wall matching and floor cross-check. Its transform is assumed calibrated.");
    const sl=hx("select","",undefined,refField),none=hx("option","",ref.n>1?"(choose)":"(none found)",sl);none.value="";
    for(const s of lidars()){const o=hx("option","",`${nameOf(s)}  [${s.topic}]`,sl);o.value=s.topic;}
    sl.value=ref.s?ref.s.topic:"";sl.onchange=()=>{refChoice=sl.value||null;resetResults();persist();draw();analyse();};
    if(ref.s)hx("span","font-size:11px;"+muted,`frame ${ref.s.frame||"-"}${ref.how==="only LiDAR found"?" (only LiDAR found)":""}`,refField).className="ci-sublabel";
    const gzField=field("Ground z (m)","Height of the model ground plane in the root frame. Defaults to minus the configured base-link height for models listed in MODEL_CONFIG; otherwise enter it manually.");
    const gi=hx("input","width:90px",undefined,gzField);gi.type="number";gi.step="0.001";gi.placeholder=gp.error?"required":"model";gi.value=groundZ===null?"":String(groundZ);
    gi.onchange=()=>{const v=parseFloat(gi.value);groundZ=Number.isFinite(v)?v:null;resetResults();persist();draw();analyse();};
    hx("span","font-size:11px;"+muted,gp.error?"unknown":`${gp.z.toFixed(4)}  ${gp.src}`,gzField).className="ci-sublabel";
    const bandField=field("Green band ± (mm)","Floor points within this distance of the ground plane count as green (aligned). Default 30 mm.");
    const bi=hx("input","width:70px",undefined,bandField);bi.type="number";bi.step="1";bi.value=String(bandMm);
    bi.onchange=()=>{const v=parseFloat(bi.value);bandMm=Number.isFinite(v)&&v>0?v:30;resetResults();persist();draw();analyse();};
    /* motion status: are we scoring stationary frames from a moving snapshot? */
    const mSrc=motionSourceOf(motion),latestCls=lastTime?classifyMotion(lastTime,motion):{state:"unknown"};
    const selStat=selCam?statOf(selCam):{seen:0,moving:0},selSamples=selCam?(samples.get(selCam)||[]):[];
    const selStationary=selSamples.filter(x=>x.motion==="stationary").length;
    const motionLine=hx("div","display:flex;gap:8px;flex-wrap:wrap;align-items:center;margin-top:6px;font-size:12px",undefined,A);
    const pill=(txt,bg,tip)=>{const s=hx("span",`display:inline-block;padding:2px 10px;border-radius:999px;color:#fff;font-weight:600;background:${bg}`,txt,motionLine);if(tip)s.title=tip;return s;};
    if(!hasMotionSignal())pill("? Motion unknown","#6b7280","No odometry, dynamic TF or LaserScan in this recording, so stationary frames cannot be selected. Scores use the first usable frames; check the per-frame spread.");
    else if(latestCls.state==="stationary")pill("⏸ Stationary","#15803d",`Robot is stationary according to ${mSrc||latestCls.source}. Stationary frames are being scored.`);
    else if(latestCls.state==="moving")pill("▶ Moving — waiting for a pause","#c2410c",`Robot is moving according to ${mSrc||latestCls.source}. Moving frames are skipped; scoring resumes when it pauses.`);
    else pill("? Motion unknown","#6b7280","Motion signal present but no sample near the current time yet.");
    const selUnknown=selSamples.filter(x=>x.motion==="unknown").length;
    if(selCam)hx("span",muted,selSamples.length||selStat.moving
      ?`Scored on ${selStationary} stationary frame${selStationary===1?"":"s"}${selUnknown?` + ${selUnknown} motion-unknown`:""} (of ${selStat.seen} seen${selStat.moving?`, ${selStat.moving} moving skipped`:""})${mSrc?` · motion via ${mSrc}`:""}`
      :`Frames seen: ${selStat.seen}${mSrc?` · motion via ${mSrc}`:""}`,motionLine);
    const fewStationary=cams.length&&cams.every(c=>(samples.get(c.topic)||[]).length<CFG.minFrames)
      &&cams.some(c=>statOf(c.topic).moving>=5);
    if(fewStationary){const n=Math.max(0,...cams.map(c=>(samples.get(c.topic)||[]).length));
      hx("div",WARN,`⚠  Only ${n} stationary frame${n===1?"":"s"} found — record stationary or a longer snapshot.${n?" Result below is provisional.":""}`,A);}
    if(gp.error)hx("div",WARN,"⚠  "+gp.error,A);
    if(no3d&&sensors.size)hx("div",WARN,"⚠  No 3D LiDAR: camera floor is compared with the model ground only. Walls and X/Y/yaw are not checked.",A);
    /* B. camera results */
    if(!cams.length){hx("div",PANEL,sensors.size?"Insufficient data: no camera point cloud found (check roles under Engineering details).":"Waiting for point-cloud topics. Press play if the recording is paused.",root);details(root,cams,id,ref,gp);return;}
    if(!selCam||!cams.some(c=>c.topic===selCam))selCam=cams[0].topic;
    const B=hx("div","display:grid;gap:8px;grid-template-columns:repeat(auto-fit,minmax(200px,1fr))",undefined,root);B.className="ci-cards";
    for(const c of cams){const S=samples.get(c.topic)||[],p=pools[c.topic];
      const sel=selCam===c.topic;
      const card=hx("div",`min-width:0;overflow-wrap:anywhere;padding:9px 12px;border-radius:12px;cursor:pointer;background:rgba(128,128,128,.07);box-shadow:0 1px 3px rgba(0,0,0,.12);border:${sel?"2px solid #38bdf8":"2px solid rgba(128,128,128,.25)"}`,undefined,B);
      card.className="ci-card";card.title="Click to view this camera in the plot below";
      card.onclick=()=>{selCam=c.topic;draw();};
      const cardHead=hx("div","display:flex;gap:8px;align-items:center;justify-content:space-between",undefined,card);
      hx("div","font-size:12px;font-weight:600;letter-spacing:.04em;text-transform:uppercase;"+(sel?"color:#38bdf8":muted),camName(c),cardHead);
      if(sel)hx("span","font-size:10px;font-weight:700;letter-spacing:.05em;color:#0284c7;background:rgba(56,189,248,.18);border:1px solid rgba(56,189,248,.5);padding:1px 7px;border-radius:999px","VIEWING",cardHead);
      const status=p.status||"Insufficient data";
      if(p.status){const big=hx("div","display:flex;align-items:baseline;gap:8px;margin-top:4px",undefined,card);
        const num=hx("span","font-size:32px;font-weight:800;line-height:1.05;font-variant-numeric:tabular-nums",p.g.toFixed(1)+"%",big);num.className="ci-num";
        num.title=`Share of this camera's floor points within ±${bandMm} mm of the model ground plane, pooled over ${p.frames} frames (${p.N.toLocaleString()} floor points).`;
        hx("span","font-size:12px;"+muted,"green",big);}
      else hx("div","font-size:32px;font-weight:800;line-height:1.05;margin-top:4px;"+muted,"–",card).className="ci-num";
      const badge=hx("span",`display:inline-block;margin:4px 0 6px;padding:2px 10px;border-radius:999px;color:#fff;font-size:12px;font-weight:600;background:${BADGE[status]||"#6b7280"}`,status+(p.provisional?" (provisional)":""),card);
      badge.title=">90% Excellent · >80% Good · ≥60% Partial · ≥40% Poor · below that Misaligned. Thresholds are not yet validated.";
      if(p.status){
        const bar=hx("div","display:flex;height:9px;border-radius:5px;overflow:hidden;background:rgba(128,128,128,.2)",undefined,card);
        bar.title=`Green ${p.g.toFixed(1)}% within ±${bandMm} mm · Red ${p.r.toFixed(1)}% above the plane · Blue ${p.b.toFixed(1)}% below the plane`;
        for(const[w,col]of[[p.g,COL.green],[p.r,COL.red],[p.b,COL.blue]])if(w>0)hx("div",`width:${w}%;background:${col}`,undefined,bar);
        const legRow=hx("div","display:flex;gap:12px;flex-wrap:wrap;font-size:11px;margin-top:4px;font-variant-numeric:tabular-nums",undefined,card);legRow.className="ci-legend";
        for(const[col,t,v,tip]of[[COL.green,"green",p.g,"Within the green band of the ground plane"],[COL.red,"above",p.r,"Floor points above the ground plane"],[COL.blue,"below",p.b,"Floor points below the ground plane"]]){
          const item=hx("span","",undefined,legRow);item.title=tip;
          hx("span",`color:${col}`,"● ",item);hx("span","",`${t} ${v.toFixed(1)}%`,item);}
        if(p.direction&&p.status!=="Excellent alignment")hx("div","font-size:11px;margin-top:3px;"+muted,"Floor is "+p.direction,card).className="ci-direction";
        const grid=hx("div","display:grid;grid-template-columns:repeat(4,minmax(0,1fr));gap:5px 10px;margin-top:8px;padding-top:8px;border-top:1px solid rgba(128,128,128,.2)",undefined,card);grid.className="ci-metrics";
        const metric=(label,value,tip)=>{const m=hx("div","min-width:0",undefined,grid);if(tip)m.title=tip;
          hx("div",LABEL,label,m);hx("div","font-size:13px;font-weight:600;font-variant-numeric:tabular-nums;white-space:nowrap",value,m);};
        metric("Height",(p.height>=0?"+":"")+p.height.toFixed(0)+" mm","Median height of the camera's floor points relative to the model ground plane. Near 0 is aligned; positive means the floor appears too high.");
        metric("Angle",p.angle.toFixed(2)+"°","Tilt between the camera's fitted floor plane and level. Includes real floor slope / robot pitch, not only calibration error.");
        metric("Frames",S.some(x=>x.motion==="stationary")?`${p.frames} stat.`:String(p.frames),`Frames pooled for this score (minimum ${CFG.minFrames}, up to ${CFG.maxFrames}); ${statOf(c.topic).seen} camera frames seen, ${statOf(c.topic).moving} moving frames skipped.`);
        if(p.spread)metric("Spread",`${p.spread.min.toFixed(0)}–${p.spread.max.toFixed(0)}%`,"Range of green % across individual frames (σ "+p.spread.stddev.toFixed(1)+"). A wide range means frames disagree — robot motion or scene change.");
        if(p.spread&&p.spread.unstable)hx("div",WARN,"⚠  Frames disagree — robot may have been moving, or the scene changed. Re-record while stationary.",card);}
      else hx("div","font-size:12px;"+muted,fails.get(c.topic)||waits.get(c.topic)||(statOf(c.topic).moving>=5
        ?`only ${S.length} stationary frame${S.length===1?"":"s"} found — record stationary or a longer snapshot`
        :ref.s||!lidars().length?`${p.frames}/${CFG.minFrames} stationary frames collected${statOf(c.topic).moving?` (${statOf(c.topic).moving} moving skipped)`:""}`
        :ref.n>1?"choose the reference LiDAR":"no reference LiDAR"),card);}
    /* C. visualisation */
    const bar=hx("div","display:flex;gap:10px;flex-wrap:wrap;align-items:center;padding:6px 10px;border:1px solid rgba(128,128,128,.28);border-radius:12px;background:rgba(128,128,128,.07)",undefined,root);bar.className="ci-toolbar";
    const seg=(opts,cur,set)=>{const g=hx("div","display:inline-flex;border:1px solid rgba(128,128,128,.35);border-radius:8px;overflow:hidden",undefined,bar);
      for(const[v,t,tip]of opts){const b=hx("button",`padding:3px 11px;border:0;cursor:pointer;${cur===v?"font-weight:700;background:rgba(56,189,248,.25);color:inherit":"background:transparent;color:inherit;opacity:.75"}`,t,g);if(tip)b.title=tip;b.onclick=()=>{set(v);draw();};}};
    seg([["top","Top","Look down from above"],["side","Side","Look from the side"],["3d","3D","Angled view"]],view,v=>{view=v;applyPreset(v);});
    seg([["crop","Cropped",`Height filter, within ${CFG.crop} m of the ground plane. Not the Toolbox's spatial crop.`],["full","Full",`Height filter, within ${CFG.full} m of the ground plane.`]],full?"full":"crop",v=>{full=v==="full";});
    const fit=hx("button","padding:3px 11px","Fit",bar);fit.title="Reset zoom, pan and rotation";fit.onclick=()=>{zoom=1;panX=0;panY=0;applyPreset(view);draw();};
    const csv=hx("button","padding:3px 11px;font-weight:600","⬇ Download CSV",bar);csv.title="Save current results as CSV (local download only)";csv.onclick=()=>downloadCsv(cams,pools,id);
    const list=samples.get(selCam)||[],i=Math.min(frameIdx[selCam]??list.length-1,list.length-1);
    const nav=hx("div","display:inline-flex;align-items:center;gap:6px",undefined,bar);
    const pv=hx("button","padding:2px 8px","◀",nav);pv.title="Previous frame";pv.onclick=()=>{frameIdx[selCam]=Math.max(0,i-1);draw();};
    hx("span","",list.length?`frame ${i+1}/${list.length}`:"no frames",nav);
    const nx=hx("button","padding:2px 8px","▶",nav);nx.title="Next frame";nx.onclick=()=>{frameIdx[selCam]=Math.min(list.length-1,i+1);draw();};
    const leg=hx("span","margin-left:auto;font-size:12px",undefined,bar);
    for(const[c,t]of[[COL.green,"on plane"],[COL.red,"above"],[COL.blue,"below"],...(no3d?[]:[[COL.lidar,"reference LiDAR"]])]){hx("span",`color:${c}`,"■ ",leg);hx("span","margin-right:8px",t,leg);}
    const viz=hx("div","border-radius:12px;border:1px solid rgba(128,128,128,.28);box-shadow:0 1px 3px rgba(0,0,0,.15);overflow:hidden",undefined,root);viz.className="ci-viz";
    const cv=hx("canvas","display:block;touch-action:none;cursor:grab",undefined,viz);
    hx("div","","drag to rotate · wheel to zoom · right-drag to pan",viz).className="ci-hint";
    const data=list[i]&&list[i].draw;
    details(root,cams,id,ref,gp,pools);
    hx("div","font-size:11px;"+muted,`Green = within ±${bandMm} mm of the model ground plane. Not a validated calibration result; the reference LiDAR transform is assumed calibrated.`,root).className="ci-footer";
    /* size the backing store after every section exists, so flex gives the canvas its final box */
    const sizeCanvas=()=>{const w=Math.max(50,Math.round(viz.clientWidth||root.clientWidth-16||640)),
      h=Math.max(50,Math.round(viz.clientHeight||260));
      if(cv.width!==w||cv.height!==h){cv.width=w;cv.height=h;}paint(cv,data);};
    sizeCanvas();if(typeof requestAnimationFrame!=="undefined")requestAnimationFrame(sizeCanvas);
    let drag=null;
    cv.onwheel=e=>{e.preventDefault();zoom=Math.max(0.3,Math.min(8,zoom*(e.deltaY<0?1.15:1/1.15)));paint(cv,data);};
    cv.oncontextmenu=e=>e.preventDefault();
    cv.onpointerdown=e=>{drag={x:e.clientX,y:e.clientY,pan:e.button===2||e.button===1||e.shiftKey,rotated:false};
      if(cv.setPointerCapture)try{cv.setPointerCapture(e.pointerId);}catch(_){}cv.style.cursor="grabbing";};
    cv.onpointermove=e=>{if(!drag)return;const dx=e.clientX-drag.x,dy=e.clientY-drag.y;drag.x=e.clientX;drag.y=e.clientY;
      if(drag.pan){panX+=dx;panY+=dy;}
      else{az+=dx*0.01;elev=clampPitch(elev+dy*0.01);if(dx||dy){drag.rotated=true;view="3d";}}
      paint(cv,data);};
    cv.onpointerup=cv.onpointercancel=()=>{const rotated=drag&&drag.rotated;drag=null;cv.style.cursor="grab";
      if(rotated)draw();};}
  /* D. engineering details */
  function details(parent,cams,id,ref,gp,pools={}){const d=hx("details",PANEL,undefined,parent);d.className="ci-details";hx("summary","cursor:pointer","Engineering details",d);d.open=detailsOpen;d.ontoggle=()=>{if(detailsOpen!==d.open){detailsOpen=d.open;setTimeout(draw,0);}};
    const sec=t=>hx("div","font-weight:bold;margin:8px 0 2px",t,d),line=t=>hx("div","font-size:12px",t,d);
    const table=(head,rows)=>{const t=hx("table","border-collapse:collapse;font-size:12px;width:100%;text-align:left",undefined,d);
      for(const[r,tag]of[[head,"th"],...rows.map(x=>[x,"td"])]){const tr=hx("tr","",undefined,t);for(const c of r)hx(tag,"padding:2px 8px;border-bottom:1px solid #8884",c,tr);}return t;};
    const warnings=[];
    if(id.model&&!id.config)warnings.push(`No confirmed configuration for model ${id.model}.`);
    warnings.push(`Green band is ±${bandMm} mm (default 30 mm). The Calibration Toolbox band is not established, so alignment percentages depend on this setting.`);
    if(id.config)warnings.push(`Hardware generation is not read from the recording: ${id.config} is assumed from the model code.`);
    const last=(samples.get(selCam)||[]).slice(-1)[0];
    if(last&&last.lidarFloorZ!==undefined){const diff=(last.lidarFloorZ-last.groundZ)*1000;if(Math.abs(diff)>20)warnings.push(`Reference LiDAR floor is ${Math.abs(diff).toFixed(0)} mm ${diff>0?"above":"below"} the ground plane.`);
      if(last.tilt>1)warnings.push(`Reference LiDAR floor is tilted ${last.tilt.toFixed(1)}° from level.`);}
    for(const[t,m]of fails)warnings.push(`${camName(sensors.get(t)||{topic:t})}: ${m}`);
    if(!hasMotionSignal())warnings.push("No odometry, dynamic TF or LaserScan signal: stationary frames could not be selected; scores use the first usable frames and rely on the per-frame spread check.");
    for(const c of cams){const p=pools[c.topic]||poolOf(c),st=statOf(c.topic);
      if(st.moving>=5&&(samples.get(c.topic)||[]).length<CFG.minFrames)warnings.push(`${camName(c)}: only ${(samples.get(c.topic)||[]).length} stationary frames found (${st.moving} moving skipped) — record stationary or a longer snapshot.`);
      if(p.spread&&p.spread.unstable)warnings.push(`${camName(c)}: per-frame green ranges ${p.spread.min.toFixed(0)}–${p.spread.max.toFixed(0)}% — frames disagree strongly; check for robot motion or scene changes and re-record while stationary.`);}
    sec("Warnings");if(warnings.length)for(const w of warnings)line("• "+w);else line("none");
    sec("Reference and ground");line(`Reference LiDAR: ${ref.s?`${ref.s.topic}, frame ${ref.s.frame||"-"}`:"not selected"}`);
    line(`Ground plane: level, z = ${gp.error?"unknown":gp.z.toFixed(4)+" m ("+gp.src+")"}; model configuration: ${id.config||"none"}`);
    sec("Motion / stationary frames");
    line(`Signal priority: odometry > dynamic TF > LaserScan stability. Active source: ${motionSourceOf(motion)||"none"} (odometry topics: ${motionTopics.odom.join(", ")||"none"}; scan topics: ${motionTopics.scan.join(", ")||"none"}; samples odom/tf/scan: ${motion.odom.length}/${motion.tf.length}/${motion.scan.length}).`);
    line(`Stationary means speed < ${MOTION.linMax} m/s and turn < ${MOTION.angMax} rad/s (odometry/TF), or median scan range change ≤ ${MOTION.scanMedianMax*1000} mm (LaserScan), for ±${MOTION.window} s around the camera frame. Moving frames are skipped, never scored.`);
    for(const c of cams){const st=statOf(c.topic),S=samples.get(c.topic)||[];
      line(`${camName(c)}: ${S.length} scored (${S.filter(x=>x.motion==="stationary").length} stationary, ${S.filter(x=>x.motion==="unknown").length} motion-unknown) of ${st.seen} seen; ${st.moving} moving skipped.`);}
    sec("Method");line(`Percentages: floor points of each camera (plane fit within ${CFG.camRadius} m of the robot and ±${CFG.full} m of the ground), pooled over the frames used, classified against the ground plane with a ±${bandMm} mm green band.`);
    line(`Cropped / Full are height filters (±${CFG.crop} m / ±${CFG.full} m) on the drawn points only. The Toolbox crop is spatial and is not reproduced.`);
    if(cams.length){sec("Cameras");table(["Camera","Frames","Floor points","Green","Per-frame green","Red","Blue","Floor angle","Floor height","Walls matched"],cams.map(c=>{const S=samples.get(c.topic)||[],p=pools[c.topic]||pool(S),w=summarizeWalls(S);
      return[camName(c),String(S.length),String(p.N||0),p.g===undefined?"-":p.g.toFixed(1)+"%",p.spread?`${p.spread.min.toFixed(0)}–${p.spread.max.toFixed(0)}% (σ ${p.spread.stddev.toFixed(1)})`:"-",p.g===undefined?"-":p.r.toFixed(1)+"%",p.g===undefined?"-":p.b.toFixed(1)+"%",p.angle===undefined?"-":p.angle.toFixed(1)+"°",p.height===undefined?"-":p.height.toFixed(0)+" mm",w.walls.length?`${w.walls.length} (X/Y/yaw ${w.both?"checkable":"not checkable"})`:"none"];}));}
    const sl=samples.get(selCam)||[];if(sl.length){sec(`Frames used: ${nameOf(sensors.get(selCam)||{topic:selCam})}`);table(["#","LiDAR gap","Floor points","Green","Red","Blue"],sl.map((s,k)=>[String(k+1),(s.gap*1000).toFixed(0)+" ms",String(s.n),(100*s.g/s.n).toFixed(1)+"%",(100*s.r/s.n).toFixed(1)+"%",(100*s.b/s.n).toFixed(1)+"%"]));}
    sec("Detected sensors");const list=[...cameras(),...lidars(),...withRole("ignore")],shown=new Set(list.map(s=>s.topic));const st=table(["Sensor","Source topic","Other representations","Frame","Role"],list.map(s=>[nameOf(s),s.topic,(s.also||[]).join(", ")||"-",s.frame||s.note||"no message yet",""]));
    list.forEach((s,k)=>{const cell=st.kids?st.kids[k+1].kids[4]:st.rows[k+1].cells[4],rs=hx("select","",undefined,cell);
      for(const r of["camera","lidar","ignore"]){const o=hx("option","",r,rs);o.value=r;}rs.value=roleOf(s);
      rs.onchange=()=>{for(const t of[s.topic,...(s.also||[])])roles[t]=rs.value;if(rs.value!=="lidar"&&refChoice===s.topic)refChoice=null;resetResults();persist();draw();analyse();};});}
  /* ---- analysis ---- */
  function analyse(){const before=JSON.stringify([...waits,...fails]);analyseOnce();if(!busy&&JSON.stringify([...waits,...fails])!==before)draw();}
  function scheduleWait(){if(waitTimer)return;waitTimer=setTimeout(()=>{waitTimer=null;draw();analyse();},700);}
  function analyseOnce(){if(busy)return;const ref=currentReference(),no3d=!lidars().length;if(!ref.s&&!no3d)return;const gp=groundPlane(),R=ref.s?clouds.get(ref.s.topic)||[]:[];if(no3d&&gp.error)return;
    for(const c of cameras()){const S=samples.get(c.topic)||[];samples.set(c.topic,S);
      if(gp.error){fails.set(c.topic,gp.error);continue;}if(S.length>=CFG.maxFrames)continue;
      let camFrames=clouds.get(c.topic)||[];
      if(!camFrames.length){if(!c.frame)waits.set(c.topic,"no readable frames received on this camera topic");continue;}
      if(!no3d&&!R.length){waits.set(c.topic,"no frames received yet on the reference LiDAR topic");continue;}
      const drop=cam=>{clouds.set(c.topic,(clouds.get(c.topic)||[]).filter(m=>m!==cam));};
      for(const cam of[...camFrames]){const t=stamp(cam);
        if(S.some(x=>Math.abs(x.t-t)<CFG.gap)){drop(cam);continue;}
        /* stationary gate: moving frames are skipped, never scored */
        const cls=classifyMotion(t,motion);
        if(cls.state==="moving"){statOf(c.topic).moving++;drop(cam);
          waits.set(c.topic,`robot moving (${cls.source}) — waiting for a pause; ${statOf(c.topic).moving} moving frames skipped`);continue;}
        if(cls.state==="unknown"&&hasMotionSignal()){
          /* motion data for t+window may not have arrived yet: wait briefly,
             then fall back to scoring marked motion-unknown (end of bag etc.) */
          const wallAge=Date.now()-(frameWall.get(cam)||0);
          if(latestMotionT()<t+MOTION.window&&wallAge<2500){waits.set(c.topic,"waiting for motion data around this frame…");scheduleWait();break;}}
        const lid=no3d?{msg:null,gap:0}:closest(R,t);if(!no3d&&!lid.msg){waits.set(c.topic,`no reference frame within ${CFG.pair*1000} ms (nearest ${Math.round(lid.gap*1000)} ms)`);continue;}
        busy=true;setTimeout(()=>{try{const r=evaluate(cam,lid.msg,gp);if(r.fail)fails.set(c.topic,r.fail);else{waits.delete(c.topic);r.t=t;r.gap=lid.gap;r.motion=cls.state;r.motionSource=cls.source;S.push(r);if(S.length>=CFG.minFrames)fails.delete(c.topic);}}
          catch(e){fails.set(c.topic,"analysis error: "+e.message);}
          drop(cam);busy=false;draw();analyse();},0);return;}}}
  function evaluate(camMsg,lidMsg,gp){if(!lidMsg){const C=points(camMsg,tf);return C.error?{fail:"camera: "+C.error}:score(C.pts,{n:[0,0,1],a:[0,0,gp.z],walls:[],lid:new Float32Array(0),band:bandMm/1000});}
    const L=points(lidMsg,tf),C=points(camMsg,tf);
    if(L.error)return{fail:(/tree|no transforms/.test(L.error)?"":"reference LiDAR: ")+L.error};if(C.error)return{fail:(/tree|no transforms/.test(C.error)?"":"camera: ")+C.error};
    if(L.root!==C.root)return{fail:"camera and reference are in different transform trees"};
    let base=baseRefCache.get(lidMsg);if(!base){base=reference(L.pts);baseRefCache.set(lidMsg,base);}
    if(base.fail)return{fail:base.fail};
    const ref={...base,a:[0,0,gp.z],band:bandMm/1000},r=score(C.pts,ref);if(r.fail)return r;
    r.groundZ=gp.z;r.lidarFloorZ=base.lidarFloorZ;r.tilt=base.tilt;return r;}
  context.onRender=(state,done)=>{try{
    const all=state.topics||[];names=all.map(t=>t.name);
    const pcs=all.filter(t=>/PointCloud2$/.test(t.schemaName)),tfs=all.filter(t=>/(^|\/)tf(_static)?$/.test(t.name));
    const odoms=all.filter(t=>/Odometry$/.test(t.schemaName||""));
    /* LaserScan stability signal: prefer nav scans; bottom/cliff scans see too
       little of the world to judge motion reliably */
    const scans=all.filter(t=>/LaserScan$/.test(t.schemaName||"")&&!/bottom|cliff/i.test(t.name));
    const key=JSON.stringify([pcs.map(t=>t.name),tfs.map(t=>t.name),odoms.map(t=>t.name),scans.map(t=>t.name)]);
    if(key!==topicKey){topicKey=key;tf=new Map();sensors=new Map(pcs.map(t=>[t.name,{topic:t.name,converted:t.schemaName!==PC2,note:t.schemaName===PC2||t.convertibleTo?.includes(PC2)?"":"needs the Cloudini converter extension"}]));resetAll();
      motionTopics={odom:odoms.map(t=>t.name),scan:scans.map(t=>t.name)};
      context.subscribe([...pcs.map(t=>({topic:t.name,convertTo:t.schemaName===PC2?undefined:PC2})),...tfs.map(t=>({topic:t.name,preload:t.name.endsWith("tf_static")})),...odoms.map(t=>({topic:t.name})),...scans.map(t=>({topic:t.name}))]);draw();}
    let redraw=false;
    for(const ev of [...(state.allFrames||[]),...(state.currentFrame||[])]){try{
      if(odoms.some(t=>t.name===ev.topic)){addMotion("odom",odomMotion(ev.message));continue;}
      if(scans.some(t=>t.name===ev.topic)){const prev=lastScan.get(ev.topic);
        if(prev&&stamp(ev.message)>stamp(prev))addMotion("scan",scanStability(prev,ev.message));
        if(!prev||stamp(ev.message)>=stamp(prev))lastScan.set(ev.topic,ev.message);continue;}
      if(tfs.some(t=>t.name===ev.topic)){for(const x of ev.message.transforms){addTf(tf,x);
          /* dynamic TF motion: pose speed of base-like frames (not tf_static) */
          if(!ev.topic.endsWith("tf_static")&&(/base/.test(x.child_frame_id)||/^(odom|map|world)$/.test(x.header.frame_id))){
            const tr=x.transform.translation,pose={t:stamp(x),x:tr.x,y:tr.y,yaw:yawOf(x.transform.rotation)};
            const pk=x.header.frame_id+"->"+x.child_frame_id,prev=lastTfPose.get(pk);
            if(prev&&pose.t>prev.t)addMotion("tf",poseMotion(prev,pose));
            if(!prev||pose.t>=prev.t)lastTfPose.set(pk,pose);}}continue;}
      const s=sensors.get(ev.topic);if(!s||!state.currentFrame||!state.currentFrame.includes(ev)||seenMsgs.has(ev.message))continue;
      seenMsgs.add(ev.message);
      const t=stamp(ev.message);if(lastTime&&(Math.abs(t-lastTime)>60||t<lastTime-1))resetAll();lastTime=t;
      if(!s.frame){s.frame=ev.message.header.frame_id;redraw=true;}
      if(roleOf(s)==="camera")statOf(ev.topic).seen++;
      frameWall.set(ev.message,Date.now());
      const b=clouds.get(ev.topic)||[],cap=roleOf(s)==="lidar"?20:12;b.push(ev.message);if(b.length>cap)b.shift();clouds.set(ev.topic,b);
    }catch(e){/* one malformed message must not stop the panel */}}
    if(redraw)draw();analyse();}catch(e){}done();};
  let resizeTimer=null,observer=null;
  if(typeof ResizeObserver!=="undefined"){observer=new ResizeObserver(()=>{clearTimeout(resizeTimer);resizeTimer=setTimeout(()=>{const w=root.clientWidth,h=root.clientHeight;if(Math.abs(w-lastW)>4||Math.abs(h-lastH)>4){lastW=w;lastH=h;draw();}},120);});observer.observe(root);}
  context.watch("topics");context.watch("currentFrame");context.watch("allFrames");draw();
  return()=>{if(observer)observer.disconnect();root.remove();};}
module.exports={activate:ctx=>ctx.registerPanel({name:"Calibration Inspector",initPanel}),
  _test:{physical,points,reference,score,pool,statusOf,direction,summarizeWalls,quat,addTf,chain,identify,MODEL_CONFIG,CFG,closest,projectPoint,VIEW_PRESETS,clampPitch,
    MOTION,odomMotion,poseMotion,scanStability,classifyMotion,selectStationaryFrames,motionSourceOf}};
