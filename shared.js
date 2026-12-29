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
// ---- Movement estimator: learns speeds and route paths from past reports (metres) ----
const Learn=(()=>{let trails={},f=.85,num=0,den=0;const err=[],base=[],hyp=Math.hypot,PI=Math.PI;
 const turn=(a,b)=>Math.abs(((a-b)%(2*PI)+3*PI)%(2*PI)-PI);
 // path ahead of (x,y): follow the best matching earlier trail on this route, else go straight
 function path(b,x,y,a,need){let best=null,bd=60;
  for(const t of trails[b.route]||[]){if(t===b.trail)continue;const p=t.p;for(let i=0;i<p.length-1;i++){const[x0,y0]=p[i],[x1,y1]=p[i+1],dx=x1-x0,dy=y1-y0,L=hyp(dx,dy);if(L<5||L>900)continue;
   const u=((x-x0)*dx+(y-y0)*dy)/L/L;if(u<0||u>1)continue;const d=hyp(x0+u*dx-x,y0+u*dy-y);if(d<bd&&turn(Math.atan2(dx,dy),a)<.7){bd=d;best=[p,i+1]}}}
  const out=[[x,y]];let left=need;const hint=best?best[0].slice(best[1],best[1]+40):null;
  if(best){for(let[p,i]=best;i<p.length&&left>0;i++){const q=out[out.length-1],d=hyp(p[i][0]-q[0],p[i][1]-q[1]);if(d<1)continue;out.push(p[i]);left-=d}}
  if(left>0){const n=out.length,q=out[n-1];if(n>1)a=Math.atan2(q[0]-out[n-2][0],q[1]-out[n-2][1]);out.push([q[0]+Math.sin(a)*left,q[1]+Math.cos(a)*left])}
  return{p:out,learned:!!best,hint}}
 function at(b,sec){let d=b.v*f*Math.max(0,Math.min(100,sec));const p=b.path.p;for(let i=0;i<p.length-1;i++){const dx=p[i+1][0]-p[i][0],dy=p[i+1][1]-p[i][1],L=hyp(dx,dy);if(d<=L||i===p.length-2){const u=L?Math.min(1,d/L):0;return[p[i][0]+dx*u,p[i][1]+dy*u,L?Math.atan2(dx,dy):b.dir]}d-=L}return[...p[0],b.dir]}
 // b: persistent bus state. x,y metres, dir radians, sp m/s, t seconds
 function report(b,x,y,dir,sp,t){
  if(b.t!=null){const dt=t-b.t;if(dt<=0)return false;const mv=hyp(x-b.rx,y-b.ry);
   if(dt>200||mv/dt>35){b.ema=null;b.trail=null}
   else{if(b.v>1&&mv>15&&dt<100){const g=at(b,dt);err.push(hyp(g[0]-x,g[1]-y));base.push(mv);if(err.length>1500){err.shift();base.shift()}
     num=num*.998+mv;den=den*.998+b.v*dt;if(den>5000)f=Math.max(.6,Math.min(1.2,num/den))}
    b.ema=b.ema==null?mv/dt:.6*b.ema+.4*mv/dt}}
  if(b.trail&&b.trailRoute!==b.route)b.trail=null;
  if(b.route){if(!b.trail){b.trail={p:[]};b.trailRoute=b.route;const l=trails[b.route]??=[];l.push(b.trail);if(l.length>20)l.shift()}
   const p=b.trail.p,q=p[p.length-1];if(!q||hyp(q[0]-x,q[1]-y)>15){p.push([Math.round(x),Math.round(y)]);if(p.length>250)p.shift()}}
  Object.assign(b,{t,rx:x,ry:y,dir,v:b.ema==null?sp:.5*sp+.5*b.ema});b.path=path(b,x,y,dir,b.v*1.2*100+1);return true}
 const gone=(b,sec)=>b.v*f*Math.max(0,Math.min(100,sec));
 const mean=a=>a.reduce((s,x)=>s+x,0)/a.length;
 return{report,at,gone,stats:()=>err.length<50?null:{err:mean(err),base:mean(base),f,n:err.length},
  save:()=>JSON.stringify({f,num,den,trails:Object.fromEntries(Object.entries(trails).map(([k,l])=>[k,l.filter(t=>t.p.length>3).map(t=>t.p)]))}),
  load:s=>{const o=JSON.parse(s);f=o.f;num=o.num;den=o.den;trails=Object.fromEntries(Object.entries(o.trails).map(([k,l])=>[k,l.map(p=>({p}))]))}}})();
if(typeof module!=='undefined')module.exports={read,Learn};
