// Used by both the web page and the hourly robot
// ---- Feed reader (GTFS realtime protobuf) ----
function fields(u8){const dv=new DataView(u8.buffer,u8.byteOffset,u8.byteLength),o={};let p=0;
 const vi=()=>{let r=0,m=1,b;do{if(p>=u8.length)throw Error('bad data');b=u8[p++];r+=(b&127)*m;m*=128}while(b&128);return r};
 while(p<u8.length){const t=vi(),n=Math.floor(t/8),w=t&7;let v;
  if(w===0)v=vi();else if(w===5){v=dv.getFloat32(p,true);p+=4}else if(w===1){v=dv.getFloat64(p,true);p+=8}
  else if(w===2){const l=vi();v=u8.subarray(p,p+l);p+=l}else throw Error('bad data');
  (o[n]??=[]).push(v)}return o}
const td=new TextDecoder(),str=v=>v?td.decode(v[0]):'';
function read(buf){return (fields(new Uint8Array(buf))[2]||[]).flatMap(e=>{const ev=fields(e)[4];if(!ev)return[];
 const v=fields(ev[0]);if(!v[2])return[];const pos=fields(v[2][0]),trip=v[1]?fields(v[1][0]):{},veh=v[8]?fields(v[8][0]):{};
 const lat=pos[1]?.[0],lon=pos[2]?.[0];if(!(lat>2&&lat<4.5&&lon>100&&lon<103))return[];
 return[{lat,lon,dir:pos[3]?.[0]||0,speed:pos[5]?.[0]||0,time:v[5]?.[0]||0,route:str(trip[5]),plate:str(veh[3])||str(veh[1])}]})}
// ---- Official bus routes: a bus on a known route moves along that route's line ----
const Lines=(()=>{let by={};const TYP=6.5,hyp=Math.hypot,PI=Math.PI,CELL=200,sec={};
 const turn=(a,b)=>Math.abs(((a-b)%(2*PI)+3*PI)%(2*PI)-PI);
 function load(o){by={};for(const[k,l]of Object.entries(o.lines)){const L=l.map((p,i)=>{const c=[0];for(let j=1;j<p.length;j++)c.push(c[j-1]+hyp(p[j][0]-p[j-1][0],p[j][1]-p[j-1][1]));return{id:k+'#'+i,p,c,len:c[c.length-1]}});for(const n of new Set([k,o.names[k]]))if(n)(by[n]??=[]).push(...L)}}
 const get=r=>by[r]||by[r.split(' ')[0]]||[];
 function at(L,s){const{p,c}=L;s=Math.max(0,Math.min(L.len,s));let a=0,b=c.length-1;while(b-a>1){const m=a+b>>1;c[m]<=s?a=m:b=m}const u=(s-c[a])/((c[b]-c[a])||1),dx=p[b][0]-p[a][0],dy=p[b][1]-p[a][1];return[p[a][0]+dx*u,p[a][1]+dy*u,Math.atan2(dx,dy)]}
 // which line, and how far along it. prev: last match, mv: metres moved since
 function match(route,x,y,dir,sp,prev,mv){let best=null;for(const L of get(route))for(let i=0;i<L.p.length-1;i++){const a=L.p[i],b=L.p[i+1],dx=b[0]-a[0],dy=b[1]-a[1],l2=dx*dx+dy*dy;if(!l2)continue;
   const t=Math.max(0,Math.min(1,((x-a[0])*dx+(y-a[1])*dy)/l2)),d=hyp(a[0]+t*dx-x,a[1]+t*dy-y);if(d>60)continue;const w=turn(Math.atan2(dx,dy),dir);if(sp>1&&w>1.6)continue;
   const s=L.c[i]+t*Math.sqrt(l2);let z=d+(sp>1?w*w*20:w*5);if(prev){if(prev.L===L){const ds=s-prev.s;z+=ds<-40?50:Math.min(50,Math.max(0,ds-mv*1.4-60)*.1)}else z+=25}if(!best||z<best.z)best={L,s,z}}return best}
 // learned speed on each 200 m of road, blended with this bus's own speed
 function learn(a,b,dt){const ds=Math.max(0,b.s-a.s),n=Math.max(1,Math.ceil(ds/CELL)),A=sec[b.L.id]??={};for(let j=0;j<n;j++){const k=Math.floor((a.s+ds*(j+.5)/n)/CELL),z=A[k]??=[0,0];z[0]+=ds/n;z[1]+=dt/n;if(z[1]>1800){z[0]/=2;z[1]/=2}}}
 function ahead(q,v,T){let s=q.s,n=0;const A=sec[q.L.id]||{};while(T>.01&&n++<80&&s<q.L.len){const z=A[Math.floor(s/CELL)],w=z?.5*z[1]/(z[1]+300):0,u=Math.max(.3,(1-w)*v+(z?w*z[0]/z[1]:0)),d=Math.min(u*T,CELL-s%CELL+.01);s+=d;T-=d/u}return Math.min(s,q.L.len)}
 // where each route passes a point: closest spot on every pass within r metres
 function passes(x,y,r){const out=new Map(),all=new Set(Object.values(by).flat());for(const L of all){const l=[];let cur=null;for(let i=0;i<L.p.length-1;i++){const a=L.p[i],b=L.p[i+1],dx=b[0]-a[0],dy=b[1]-a[1],l2=dx*dx+dy*dy;if(!l2)continue;
   const t=Math.max(0,Math.min(1,((x-a[0])*dx+(y-a[1])*dy)/l2)),d=hyp(a[0]+t*dx-x,a[1]+t*dy-y),s=L.c[i]+t*Math.sqrt(l2);if(d>r)continue;
   if(!cur||s-cur.end>400){cur={s,d,end:s};l.push(cur)}else{cur.end=s;if(d<cur.d){cur.d=d;cur.s=s}}}if(l.length)out.set(L,l)}return out}
 // seconds to drive from s to e: this bus's own speed counts most nearby, learned road speeds further on
 function eta(L,s,e,v){const A=sec[L.id]||{},s0=s;let T=0,n=0;while(s<e&&n++<600){const z=A[Math.floor(s/CELL)]||[0,0],road=(z[0]+TYP*150)/(z[1]+150),w=.6*Math.exp(-(s-s0)/500),d=Math.min(e-s,CELL-s%CELL+.01);T+=d/Math.max(1.2,w*v+(1-w)*road);s+=d}return T}
 return{load,match,at,learn,ahead,passes,eta,save:()=>Object.fromEntries(Object.entries(sec).map(([k,A])=>[k,Object.fromEntries(Object.entries(A).map(([c,z])=>[c,[Math.round(z[0]),Math.round(z[1])]]))])),restore:o=>Object.assign(sec,o||{}),
  slice:(q,need)=>{const i=q.L.c.findIndex(c=>c>q.s),e=q.L.c.findIndex(c=>c>q.s+need);return[at(q.L,q.s).slice(0,2),...(i<0?[]:q.L.p.slice(i,e<0?undefined:e+1))]}}})();
// ---- Movement estimator: learns speeds and route paths from past reports (metres) ----
const Learn=(()=>{let trails={},f=.85,num=0,den=0;const err=[],base=[],plain=[],hyp=Math.hypot,PI=Math.PI;
 const turn=(a,b)=>Math.abs(((a-b)%(2*PI)+3*PI)%(2*PI)-PI);
 // path ahead of (x,y): follow the best matching earlier trail on this route, else go straight
 function path(b,x,y,a,need){let best=null,bd=60;
  for(const t of trails[b.route]||[]){if(t===b.trail)continue;const p=t.p;for(let i=0;i<p.length-1;i++){const[x0,y0]=p[i],[x1,y1]=p[i+1],dx=x1-x0,dy=y1-y0,L=hyp(dx,dy);if(L<5||L>900)continue;
   const u=((x-x0)*dx+(y-y0)*dy)/L/L;if(u<0||u>1)continue;const d=hyp(x0+u*dx-x,y0+u*dy-y);if(d<bd&&turn(Math.atan2(dx,dy),a)<.7){bd=d;best=[p,i+1]}}}
  const out=[[x,y]];let left=need;const hint=best?best[0].slice(best[1],best[1]+40):null;
  if(best){for(let[p,i]=best;i<p.length&&left>0;i++){const q=out[out.length-1],d=hyp(p[i][0]-q[0],p[i][1]-q[1]);if(d<1)continue;out.push(p[i]);left-=d}}
  if(left>0){const n=out.length,q=out[n-1];if(n>1)a=Math.atan2(q[0]-out[n-2][0],q[1]-out[n-2][1]);out.push([q[0]+Math.sin(a)*left,q[1]+Math.cos(a)*left])}
  return{p:out,learned:!!best,hint}}
 const cap=s=>Math.max(0,Math.min(100,s));
 function at(b,sec){if(b.q)return Lines.at(b.q.L,Lines.ahead(b.q,b.v,cap(sec)));let d=b.v*f*Math.max(0,Math.min(100,sec));const p=b.path.p;for(let i=0;i<p.length-1;i++){const dx=p[i+1][0]-p[i][0],dy=p[i+1][1]-p[i][1],L=hyp(dx,dy);if(d<=L||i===p.length-2){const u=L?Math.min(1,d/L):0;return[p[i][0]+dx*u,p[i][1]+dy*u,L?Math.atan2(dx,dy):b.dir]}d-=L}return[...p[0],b.dir]}
 // b: persistent bus state. x,y metres, dir radians, sp m/s, t seconds
 function report(b,x,y,dir,sp,t){
  if(b.t!=null){const dt=t-b.t;if(dt<=0)return false;const mv=hyp(x-b.rx,y-b.ry);
   if(dt>200||mv/dt>35){b.ema=null;b.trail=null}
   else{if(b.v>1&&mv>15&&dt<100){const g=at(b,dt);err.push(hyp(g[0]-x,g[1]-y));base.push(mv);{const g0=b.q?Lines.at(b.q.L,b.q.s+b.v*dt):g;plain.push(hyp(g0[0]-x,g0[1]-y))}if(err.length>1500){err.shift();base.shift();plain.shift()}
     num=num*.998+mv;den=den*.998+b.v*dt;if(den>5000)f=Math.max(.6,Math.min(1.2,num/den))}
    b.ema=b.ema==null?mv/dt:.6*b.ema+.4*mv/dt}}
  {const old=b.t!=null&&t-b.t<200?b.q:null,q=b.route?Lines.match(b.route,x,y,dir,sp,old,old?hyp(x-b.rx,y-b.ry):0):null;
   if(old&&q&&q.L===old.L&&t-b.t<100&&q.s>=old.s-20&&q.s-old.s<35*(t-b.t))Lines.learn(old,q,t-b.t);b.q=q}
  if(b.trail&&b.trailRoute!==b.route)b.trail=null;
  if(b.route){if(!b.trail){b.trail={p:[]};b.trailRoute=b.route;const l=trails[b.route]??=[];l.push(b.trail);if(l.length>20)l.shift()}
   const p=b.trail.p,q=p[p.length-1];if(!q||hyp(q[0]-x,q[1]-y)>15){p.push([Math.round(x),Math.round(y)]);if(p.length>250)p.shift()}}
  Object.assign(b,{t,rx:x,ry:y,dir,v:b.ema==null?sp:.5*sp+.5*b.ema});b.path=b.q?{p:Lines.slice(b.q,b.v*120+1),learned:true,hint:null}:path(b,x,y,dir,b.v*1.2*100+1);return true}
 const gone=(b,sec)=>b.v*f*Math.max(0,Math.min(100,sec));
 const mean=a=>a.reduce((s,x)=>s+x,0)/a.length;
 return{report,at,gone,reset:()=>{err.length=base.length=plain.length=0},stats:()=>err.length<50?null:{err:mean(err),base:mean(base),plain:mean(plain),f,n:err.length},
  save:()=>JSON.stringify({f,num,den,speeds:Lines.save(),trails:Object.fromEntries(Object.entries(trails).map(([k,l])=>[k,l.filter(t=>t.p.length>3).map(t=>t.p)]))}),
  load:s=>{const o=JSON.parse(s);Lines.restore(o.speeds);f=o.f;num=o.num;den=o.den;trails=Object.fromEntries(Object.entries(o.trails).map(([k,l])=>[k,l.map(p=>({p}))]))}}})();
if(typeof module!=='undefined')module.exports={read,Learn,Lines};
