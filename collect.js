// Hourly robot: watches the live feed for a while, learns, then writes learned.json
const fs=require('fs'),{read,Learn,Lines}=require('./shared.js');
Lines.load(JSON.parse(fs.readFileSync(__dirname+'/routes.json','utf8')));
const FILE=process.argv[2]||'learned.json',MIN=+(process.argv[3]||20),R=Math.PI/180;
const FEEDS=['rapid-bus-kl','rapid-bus-mrtfeeder'].map(c=>'https://api.data.gov.my/gtfs-realtime/vehicle-position/prasarana/?category='+c);
let runs=[];
// Use the main file. If it is missing or damaged, use the newest good backup instead.
const path=require('path'),DIR=path.join(path.dirname(FILE),'backups');
const list=()=>fs.existsSync(DIR)?fs.readdirSync(DIR).filter(f=>/^\d{4}-\d\d-\d\d\.json$/.test(f)).sort().reverse():[];
let before=0,from=null;
for(const f of[FILE,...list().map(x=>path.join(DIR,x)),'learned.json']){try{const t=fs.readFileSync(f,'utf8'),o=JSON.parse(t),n=Object.keys(o.trails).length;if(!n||!(o.f>0))throw Error('empty');Learn.load(t);runs=o.runs||[];before=n;from=f;break}catch(e){console.log('Cannot use',f,'-',e.message)}}
if(!from){console.error('No usable learning found. Stopping so nothing gets overwritten.');process.exit(1)}
console.log('Starting from',from,'with',before,'routes');
const buses=new Map(),sleep=ms=>new Promise(r=>setTimeout(r,ms));let good=0,seen=Date.now();
// every BLOCK minutes: note the score, start a fresh one, and save to disk
const BLOCK=+(process.argv[4]||20);
function save(){const s=Learn.stats();Learn.reset();if(s){runs.push({t:Date.now(),error:Math.round(s.err),withoutLearning:Math.round(s.plain),way:'routes',noGuess:Math.round(s.base),n:s.n})}
 const out=JSON.stringify({runs:runs.slice(-2000),...JSON.parse(Learn.save())}),after=Object.keys(JSON.parse(out).trails).length;
 if(after<before*.7){console.error('Learning shrank from',before,'to',after,'routes. Not saving.');process.exit(1)}
 fs.writeFileSync(FILE,out);
 fs.mkdirSync(DIR,{recursive:true});fs.writeFileSync(path.join(DIR,new Date(Date.now()+288e5).toISOString().slice(0,10)+'.json'),out);
 for(const f of list().slice(7))fs.unlinkSync(path.join(DIR,f));
 console.log(new Date().toISOString(),'buses seen:',buses.size,'| result:',JSON.stringify(s))}
(async()=>{const end=Date.now()+MIN*60000;let next=Date.now()+BLOCK*60000;
 while(Date.now()<end){const t0=Date.now();if(t0>=next){next+=BLOCK*60000;if(good)save()}
  if(t0-seen>15*60000){console.log('No buses for 15 minutes, stopping early.');break}
  await Promise.all(FEEDS.map(async(u,i)=>{try{const r=await fetch(u,{signal:AbortSignal.timeout(20000)});if(!r.ok)throw Error('HTTP '+r.status);
    for(const b of read(await r.arrayBuffer())){if(!b.plate||!b.time)continue;seen=Date.now();const k=i+b.plate;let m=buses.get(k);if(!m)buses.set(k,m={});m.route=b.route;Learn.report(m,b.lon*111160,b.lat*110574,b.dir*R,b.speed/3.6,b.time)}good++}
   catch(e){console.log('Feed problem:',e.message)}}));
  await sleep(Math.max(0,30000-(Date.now()-t0)))}
 if(!good){console.error('The feed never answered, so nothing was saved.');process.exit(1)}
 save()})();
