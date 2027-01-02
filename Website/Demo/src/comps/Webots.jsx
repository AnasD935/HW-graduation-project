import {useState,useEffect} from "react";
import "./Webots.css";

const cases={normal:"Three pots",dynamic:"Unexpected obstacle",heights:"Changed heights",blocked:"Blocked route",missing:"Missing marker",pump:"Pump failure",slip:"Wheel slip + camera noise",drift:"Docking drift"};
const X=x=>230+100*x, Y=y=>240-100*y;
const offline=window.webotsRuns;

export default function Webots(){
 const [scenario,select]=useState("normal"),[live,setLive]=useState(false);
 const [d,set]=useState({}),[error,fail]=useState(""),[i,seek]=useState(0),[playing,play]=useState(false);
 const trace=d.trace||[], last=Math.max(0,trace.length-1);
 useEffect(()=>{
   let done=false,timer;
   async function read(){
     try{
       const data=offline?offline[scenario]:await fetch("/api/webots?case="+(live?"live":scenario),{cache:"no-store"}).then(r=>r.json());
       if(done)return;
       set(data);seek(Math.max(0,(data.trace?.length||1)-1));
       fail(live&&!data.active&&(!data.status||data.status==="Running")?"Webots exited without a final report.":"");
       if(data.active)timer=setTimeout(read,450);
     }catch{if(!done)fail("Open the local ViraBot server to load Webots runs.")}
   }
   read();return ()=>{done=true;clearTimeout(timer)};
 },[scenario,live]);
 useEffect(()=>{
   if(!playing)return;
   if(i>=last){play(false);return}
   const id=setTimeout(()=>seek(i+1),32);
   return ()=>clearTimeout(id);
 },[i,last,playing]);
 async function command(action){
   try{
     const res=await fetch("/api/webots",{method:"POST",headers:{"Content-Type":"application/json","X-ViraBot":"dashboard"},body:JSON.stringify({action,case:scenario})});
     if(!res.ok)throw Error();
     if(action==="start"){play(false);set({active:scenario});setLive(true)}
   }catch{fail("Could not send command. Check Webots and the local server.")}
 }
 const [t,x,y,z,tag,phase,a]=trace[i]||[0,0,-1.3,.51,0,"Home",0];
 const extra=d.events?.find(e=>e.phase==="New obstacle");
 return <section className="wb">
 <small>VIRABOT &nbsp; / &nbsp; WEBOTS R2025a &nbsp; · &nbsp; SIMULATION ONLY</small>
 <h1>Three-pot navigation</h1>
 <div className="wbbar">
 <select aria-label="Scenario" disabled={!!d.active} value={scenario} onChange={e=>{play(false);setLive(false);select(e.target.value)}}>
 {Object.entries(cases).map(([k,v])=><option key={k} value={k}>{v}</option>)}</select>
 {live&&<button disabled={!!d.active} onClick={()=>setLive(false)}>Saved run</button>}
 {!offline&&(d.active?<button onClick={()=>command("stop")}>Stop Webots</button>:<button disabled={!d.available} onClick={()=>{if(live){setLive(false)}else command("start")}}>{live?"Back to scenarios":"Run Webots"}</button>)}
 <strong>{offline||!live?"Recorded":"Live run"} · {d.status||"Loading"} {d.reason&&" / "+d.reason}</strong>
 </div>
 {error&&<p role="alert">{error} <a href="http://127.0.0.1:8765/#/webots">Local dashboard</a></p>}
 <div className="wbgrid"><article>
 <div className="wbbar"><strong>{phase} · {tag?"Pot "+tag:"Home"}</strong><span>Probe {Math.round(z*1000)} mm</span><span>{t.toFixed(1)} s</span></div>
 <svg viewBox="0 0 460 420" aria-label="Route map">
 <defs><pattern id="tiles" width="50" height="50" patternUnits="userSpaceOnUse" x="30" y="40"><path d="M50 0H0V50" fill="none" stroke="#d5e5df"/></pattern></defs>
 <rect width="460" height="420" fill="url(#tiles)"/>
 {d.obstacles?.map(([u,v],j)=>j===3&&extra&&t<extra.t?null:<rect key={j} x={X(u)-15} y={Y(v)-15} width="30" height="30" rx="4" fill="#dc8243"/>)}
 <polyline points={trace.slice(0,i+1).map(([,u,v])=>X(u)+","+Y(v)).join(" ")} stroke="#169983" strokeWidth="3" fill="none" strokeLinejoin="round"/>
 {d.pots?.map(([id,u,v,h])=><g key={id} transform={'translate('+X(u)+' '+Y(v)+')'} textAnchor="middle"><circle r="15" fill="#194d40"/><text y="5" fill="white">{id}</text><text y="34" fontSize="12">{Math.round(h*1000)} mm</text></g>)}
 <text x="230" y="407" textAnchor="middle" fontSize="11">HOME</text>
 <g transform={'translate('+X(x)+' '+Y(y)+') rotate('+(-a*180/Math.PI)+')'}><circle r="24" fill="#0b686c" opacity=".18"/><path d="M0 -19 L14 12 L0 7 L-14 12Z" fill="#084c56"/></g>
 </svg>
 <div className="wbbar"><button disabled={!last||!!d.active} onClick={()=>{if(i>=last)seek(0);play(!playing)}}>{playing?"Pause":"Replay ×8"}</button><input aria-label="Replay position" type="range" max={last} value={i} disabled={!!d.active} onChange={e=>{play(false);seek(+e.target.value)}}/></div>
 <p>Orange blocks are obstacles. Each grid square is 0.5 m.</p>
 </article>
 <div><h2>Run summary · {d.total_ml??"—"} mL</h2>
 {d.pots?.map(([id,,,h])=>{
 const r=d.results.find(row=>row.id===id);
 return <article key={id} className="wbpot">
 {d.frames?.[id]&&<img src={"data:image/jpeg;base64,"+d.frames[id]} alt={"ArUco "+id}/>}
 <div><strong>Pot {id} · {r?.outcome||"No result"}</strong>
 <p>Soil {Math.round(h*1000)} mm · Estimate {r?.soil_mm??"—"} mm</p>
 <b>{r?r.moisture+"% moisture · "+r.ml+" mL":"—"}</b></div></article>})}
 {d.frames?.[4]&&<article className="wbpot"><img src={"data:image/jpeg;base64,"+d.frames[4]} alt="Home marker"/><strong>Home · #4</strong></article>}<article><strong>Route events</strong>
 {d.events?.filter(e=>["Plan","New obstacle","Replan","Serviced","Complete"].includes(e.phase)).map((e,j)=><p key={j}>{e.t}s · {e.phase} {e.distance!=null?e.distance+" m":""} · {e.tag?"#"+e.tag:"Home"}</p>)}</article></div></div>
 <p>Pi Mission · A* transit · ArUco scan + projected pose · Simulated Mega · Temporary database. No hardware commands.</p>
 </section>
}
