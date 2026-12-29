// Keeps buses on the streets. Reads the road lines from the same map tiles the page draws,
// joins them into a network, then moves every bus along it. Units: metres, radians (0 = north).
const Roads=(()=>{
 const LON=111160,LAT=110574,hyp=Math.hypot,PI=Math.PI,OK={motorway:0,trunk:0,primary:0,secondary:0,tertiary:0,busway:0,minor:1,service:2};
 const turn=(a,b)=>Math.abs(((a-b)%(2*PI)+3*PI)%(2*PI)-PI);
 const tiles=new Map();let G=null,version=0;
 // ---- tile to lines ----
 function lines(buf,z,x,y){const l=new MVT.VectorTile(new MVT.P(new Uint8Array(buf))).layers.transportation,out=[];if(!l)return out;
  const n=2**z,ex=l.extent;for(let i=0;i<l.length;i++){const f=l.feature(i),p=f.properties,c=OK[p.class];if(f.type!==2||c===undefined)continue;
   for(const g of f.loadGeometry())out.push({c:p.ramp?Math.max(c,.5):c,ow:+p.oneway||0,br:p.brunnel||'',p:g.map(q=>{const X=(x+q.x/ex)/n,Y=(y+q.y/ex)/n;return[(X*360-180)*LON,Math.atan(Math.sinh(PI*(1-2*Y)))*180/PI*LAT]})})}
  return out}
 // ---- lines to network ----
 function build(L){const S=[],C=60,grid=new Map(),key=(i,j)=>i*1e6+j,ends=[];
  for(const l of L)for(let i=0;i<l.p.length-1;i++){const a=l.p[i],b=l.p[i+1];if(hyp(a[0]-b[0],a[1]-b[1])<.05)continue;
   const s={a,b,l,cut:[]};S.push(s);cells(a,b,0,k=>{let g=grid.get(k);if(!g)grid.set(k,g=[]);g.push(s)})}
  function cells(a,b,r,fn){const x0=Math.floor((Math.min(a[0],b[0])-r)/C),x1=Math.floor((Math.max(a[0],b[0])+r)/C),y0=Math.floor((Math.min(a[1],b[1])-r)/C),y1=Math.floor((Math.max(a[1],b[1])+r)/C);for(let i=x0;i<=x1;i++)for(let j=y0;j<=y1;j++)fn(key(i,j))}
  for(const l of L)ends.push(l.p[0],l.p[l.p.length-1]);
  // a road that ends on another road joins it there
  for(const e of ends){const seen=new Set();cells(e,e,2,k=>{for(const s of grid.get(k)||[]){if(seen.has(s))continue;seen.add(s);const q=proj(s.a,s.b,e);if(q.d<1.6&&q.t>0&&q.t<1)s.cut.push([q.t,e])}})}
  // roads that cross at the same level join; bridges and tunnels do not
  for(const g of grid.values())for(let i=0;i<g.length;i++)for(let j=i+1;j<g.length;j++){const s=g[i],t=g[j];if(s.l===t.l||s.l.br!==t.l.br||s.l.br)continue;
   const rx=s.b[0]-s.a[0],ry=s.b[1]-s.a[1],qx=t.b[0]-t.a[0],qy=t.b[1]-t.a[1],D=rx*qy-ry*qx;if(Math.abs(D)<1e-6)continue;
   const u=((t.a[0]-s.a[0])*qy-(t.a[1]-s.a[1])*qx)/D,v=((t.a[0]-s.a[0])*ry-(t.a[1]-s.a[1])*rx)/D;if(u<=0||u>=1||v<=0||v>=1)continue;
   const p=[s.a[0]+u*rx,s.a[1]+u*ry];s.cut.push([u,p]);t.cut.push([v,p])}
  const N=[],adj=[],E=[],ng=new Map(),eg=new Map(),dup=new Set();
  const node=p=>{const i=Math.floor(p[0]/2),j=Math.floor(p[1]/2);for(let a=-1;a<2;a++)for(let b=-1;b<2;b++)for(const n of ng.get((i+a)*1e8+j+b)||[])if(hyp(N[n][0]-p[0],N[n][1]-p[1])<1.6)return n;
   const n=N.push(p)-1;adj.push([]);const k=i*1e8+j;(ng.get(k)||ng.set(k,[]).get(k)).push(n);return n};
  for(const s of S){const c=s.cut.sort((x,y)=>x[0]-y[0]).map(x=>x[1]);let u=node(s.a);for(const p of[...c,s.b]){const v=node(p);if(v===u)continue;const k=Math.min(u,v)*1e7+Math.max(u,v);
    if(!dup.has(k)){dup.add(k);const w=E.push({u,v,len:hyp(N[u][0]-N[v][0],N[u][1]-N[v][1]),c:s.l.c,ow:s.l.ow})-1;adj[u].push(w);adj[v].push(w);cells(N[u],N[v],0,q=>{let g=eg.get(q);if(!g)eg.set(q,g=[]);g.push(w)})}
    u=v}}
  return{N,adj,E,eg,cells}}
 function proj(a,b,p){const dx=b[0]-a[0],dy=b[1]-a[1],L=dx*dx+dy*dy,t=L?Math.max(0,Math.min(1,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/L)):0;return{t,d:hyp(a[0]+t*dx-p[0],a[1]+t*dy-p[1])}}
 const ang=(e,d)=>{const a=G.N[d>0?e.u:e.v],b=G.N[d>0?e.v:e.u];return Math.atan2(b[0]-a[0],b[1]-a[1])};
 const can=(e,d)=>!e.ow||Math.sign(e.ow)===d;
 const pt=q=>{const e=G.E[q.e],a=G.N[e.u],b=G.N[e.v];return[a[0]+(b[0]-a[0])*q.t,a[1]+(b[1]-a[1])*q.t]};
 // ---- nearest sensible spot on a road: q={e edge, t 0..1, d direction} ----
 function near(x,y,dir,r=45){const out=[],seen=new Set(),p=[x,y];G.cells(p,p,r,k=>{for(const i of G.eg.get(k)||[]){if(seen.has(i))continue;seen.add(i);const e=G.E[i],q=proj(G.N[e.u],G.N[e.v],p);if(q.d>r)continue;
   for(const d of[1,-1]){if(!can(e,d))continue;const w=dir==null?0:turn(ang(e,d),dir);out.push({e:i,t:q.t,d,s:q.d+w*w*14+e.c*7})}}});return out.sort((a,b)=>a.s-b.s)}
 // ---- shortest drive between two spots ----
 function route(p,q,max){const E=G.E,N=G.N,ep=E[p.e],eq=E[q.e];
  if(p.e===q.e&&(q.t-p.t)*p.d>=0&&p.d===q.d)return{p:[pt(p),pt(q)],len:Math.abs(q.t-p.t)*ep.len};
  const dist=new Map(),from=new Map(),h=[],push=(c,n,l)=>{let i=h.push([c,n,l])-1;while(i){const j=(i-1)>>1;if(h[j][0]<=h[i][0])break;[h[i],h[j]]=[h[j],h[i]];i=j}},
   pop=()=>{const t=h[0],z=h.pop();if(h.length){h[0]=z;let i=0;for(;;){let j=2*i+1;if(j>=h.length)break;if(j+1<h.length&&h[j+1][0]<h[j][0])j++;if(h[i][0]<=h[j][0])break;[h[i],h[j]]=[h[j],h[i]];i=j}}return t};
  const start=(d,x)=>{const n=d>0?ep.v:ep.u,l=(d>0?1-p.t:p.t)*ep.len;if(!dist.has(n)||dist.get(n)>l+x){dist.set(n,l+x);from.set(n,[-1,l]);push(l+x,n,l)}};
  start(p.d,0);if(can(ep,-p.d))start(-p.d,60);
  const goal=q.d>0?eq.u:eq.v,done=new Set();
  while(h.length){const[c,n,l]=pop();if(done.has(n))continue;done.add(n);if(n===goal){const out=[pt(q)];let k=n;while(k!==-1){out.push(N[k]);k=from.get(k)[0]}out.push(pt(p));return{p:out.reverse(),len:l+(q.d>0?q.t:1-q.t)*eq.len,cost:c}}
   if(c>max)break;for(const i of G.adj[n]){const e=E[i],d=e.u===n?1:-1;if(!can(e,d))continue;const m=d>0?e.v:e.u,nc=c+e.len*(1+e.c*.25);if(!done.has(m)&&(dist.get(m)??1e9)>nc){dist.set(m,nc);from.set(m,[n,0]);push(nc,m,l+e.len)}}}
  return null}
 // ---- best guess of the road ahead: straightest, staying on main roads ----
 function ahead(q,need){const out=[pt(q)];let e=G.E[q.e],i=q.e,d=q.d,left=need-(d>0?1-q.t:q.t)*e.len,guard=0;
  for(;;){const n=d>0?e.v:e.u;out.push(G.N[n]);if(left<=0||++guard>400)break;const a=ang(e,d);let best=null,bs=1e9;
   for(const j of G.adj[n]){if(j===i)continue;const f=G.E[j],g=f.u===n?1:-1;if(!can(f,g))continue;const s=turn(ang(f,g),a)+Math.max(0,f.c-e.c)*.9;if(s<bs&&turn(ang(f,g),a)<2.6){bs=s;best=[j,g]}}
   if(!best)break;[i,d]=best;e=G.E[i];left-=e.len}
  return out}
 const len=p=>{let s=0;for(let i=1;i<p.length;i++)s+=hyp(p[i][0]-p[i-1][0],p[i][1]-p[i-1][1]);return s};
 const at=(p,s)=>{for(let i=0;i<p.length-1;i++){const dx=p[i+1][0]-p[i][0],dy=p[i+1][1]-p[i][1],L=hyp(dx,dy);if(s<=L&&L>0){const u=Math.max(0,s/L);return[p[i][0]+dx*u,p[i][1]+dy*u,Math.atan2(dx,dy)]}s-=L}
  let i=p.length-1;while(i>0&&hyp(p[i][0]-p[i-1][0],p[i][1]-p[i-1][1])<.01)i--;return[...p[p.length-1],i?Math.atan2(p[i][0]-p[i-1][0],p[i][1]-p[i-1][1]):0]};
 // where a point sits along a line, if it is on it
 function along(p,x,y,a){let s=0,b=null;for(let i=0;i<p.length-1;i++){const L=hyp(p[i+1][0]-p[i][0],p[i+1][1]-p[i][1]),q=proj(p[i],p[i+1],[x,y]);if(q.d<4&&L>0&&turn(Math.atan2(p[i+1][0]-p[i][0],p[i+1][1]-p[i][1]),a)<1.2&&b===null)b=s+q.t*L;s+=L}return b}
 // ---- new real position: pick the road, plan the way ahead, and get there by road ----
 // m: Learn state. x,y,a: where the bus is drawn now. hint: points earlier buses on this route went through. go: metres travelled since the report
 function plan(o,m,x,y,a,hint,go){o.road=null;if(!G||!covered(m.rx,m.ry))return;
  let c=near(m.rx,m.ry,m.v>1?m.dir:null).slice(0,6);if(!c.length)return;
  if(o.spot&&o.spot.g===G&&o.spotT!==m.t){for(const q of c){const r=route(o.spot,q,2500),st=hyp(m.rx-o.sx,m.ry-o.sy);q.s+=r?Math.min(60,Math.max(0,r.len-st*1.1)*.12):60}c.sort((p,q)=>p.s-q.s)}
  const q=c[0];q.g=G;if(o.spotT!==m.t||!o.spot||o.spot.g!==G){o.spot=q;o.sx=m.rx;o.sy=m.ry;o.spotT=m.t}
  const need=m.v*125+30;let w=null;
  if(hint){let cur=q,got=0;w=[pt(q)];for(const h of hint){if(got>=need)break;const dir=Math.atan2(h[0]-pt(cur)[0],h[1]-pt(cur)[1]);if(hyp(h[0]-pt(cur)[0],h[1]-pt(cur)[1])<25)continue;
    let best=null;for(const n of near(h[0],h[1],dir,35).slice(0,4)){const r=route(cur,n,1800);if(r){const s=r.cost+n.s*4;if(!best||s<best.s)best={s,r,n}}}
    if(!best||best.r.len>hyp(h[0]-pt(cur)[0],h[1]-pt(cur)[1])*2+120)break;w.push(...best.r.p.slice(1));got+=best.r.len;cur=best.n}
   if(got<need)w.push(...ahead(cur,need-got).slice(1))}
  else w=ahead(q,need);
  const T=at(w,go);let line=w,off=0,s=along(w,x,y,a);
  if(s===null){const c0=near(x,y,a,30)[0],c1=near(T[0],T[1],T[2],6)[0];const r=c0&&c1&&route(c0,c1,3000),st=hyp(T[0]-x,T[1]-y);
   if(r&&r.len<Math.max(350,st*2.5)&&r.len<1500){const rest=[];let z=0;for(let i=0;i<w.length;i++){if(i)z+=hyp(w[i][0]-w[i-1][0],w[i][1]-w[i-1][1]);if(z>go+.5)rest.push(w[i])}line=[...r.p,...rest];off=r.len-go;s=0}
   else s=go} // no sensible drive there: move it straight to the right road
  o.road={line,off,s,go0:go,max:len(line)}}
 function step(o,go,v,dt){const r=o.road,goal=Math.min(r.max,r.off+go),gap=goal-r.s;if(gap>900)r.s=goal;else if(gap>0)r.s+=Math.min(gap,gap*(1-Math.exp(-dt/2500)),Math.max(14,v*4)*dt/1000);return at(r.line,r.s)}
 // ---- tiles ----
 const Z=14,tx=x=>Math.floor((x/LON+180)/360*2**Z),ty=y=>{const r=y/LAT*PI/180;return Math.floor((1-Math.asinh(Math.tan(r))/PI)/2*2**Z)};
 const covered=(x,y)=>tiles.get(tx(x)+'/'+ty(y))?.lines!=null;
 function add(X,Y,buf){tiles.set(X+'/'+Y,{lines:lines(buf,Z,X,Y),X,Y})}
 function rebuild(){const all=[];for(const t of tiles.values())if(t.lines)all.push(...t.lines);G=all.length?build(all):null;version++}
 // load the tiles around a point; returns true when the network changed
 async function load(url,x,y,r){const want=[];for(let i=tx(x-r);i<=tx(x+r);i++)for(let j=ty(y+r);j<=ty(y-r);j++)if(!tiles.has(i+'/'+j))want.push([i,j]);if(!want.length)return false;
  let ok=false;await Promise.all(want.map(async([i,j])=>{const k=i+'/'+j;tiles.set(k,{X:i,Y:j});try{const q=await fetch(url.replace('{z}',Z).replace('{x}',i).replace('{y}',j),{signal:AbortSignal.timeout(20000)});if(!q.ok)throw Error(q.status);add(i,j,await q.arrayBuffer());ok=true}catch(e){tiles.delete(k);console.warn('Road tile',k,e.message)}}));
  if(tiles.size>40){const cx=tx(x),cy=ty(y);for(const[k]of[...tiles].filter(t=>t[1].lines).sort((a,b)=>hyp(b[1].X-cx,b[1].Y-cy)-hyp(a[1].X-cx,a[1].Y-cy)).slice(0,tiles.size-30))tiles.delete(k)}
  if(ok)rebuild();return ok}
 return{load,add,rebuild,plan,step,covered,near:(x,y,r)=>G?near(x,y,null,r):[],info:()=>G&&{nodes:G.N.length,edges:G.E.length,tiles:tiles.size},tx,ty,pt}})();
if(typeof module!=='undefined')module.exports={Roads};
