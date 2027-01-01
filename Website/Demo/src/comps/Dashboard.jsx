import {useEffect, useState} from "react"
import {Link} from "react-router-dom"
import {Topic} from "roslib"
import {Sprout, Droplets, TriangleAlert, CameraOff, ScanLine, ArrowUpRight} from "lucide-react"
import "./Dashboard.css"

const file = location.protocol==="file:"
function useData(url){
  const [result,set]=useState({})
  useEffect(()=>{
    if(file)return
    let live=true,timer
    const cancel=new AbortController()
    async function load(){
      try{
        const r=await fetch(url,{cache:"no-store",signal:cancel.signal})
        if(!r.ok)throw Error()
        const data=await r.json()
        if(live)set({url,data})
      }catch{if(live)set({url,error:true})}
      finally{if(live)timer=setTimeout(load,3000)}
    }
    load()
    return ()=>{live=false;clearTimeout(timer);cancel.abort()}
  },[url])
  return result.url===url?result:{}
}
function useTelemetry(ros,name){
  const [sample,set]=useState(null)
  useEffect(()=>{
    if(!ros)return
    let timer
    const topic=new Topic({ros,name:"/virabot/"+name,messageType:"std_msgs/msg/Float32"})
    function update({data}){
      if(!Number.isFinite(data)||data<0||(name==="water_level"&&data>100))return
      clearTimeout(timer)
      set({ros,data})
      timer=setTimeout(()=>set(null),2600)
    }
    topic.subscribe(update)
    return ()=>{clearTimeout(timer);topic.unsubscribe(update)}
  },[ros,name])
  return ros&&sample?.ros===ros?sample.data:null
}
function stamp(s){
  if(!s)return ""
  return new Date(s.replace(" ","T")+(/(Z|[+-]\d\d:\d\d)$/.test(s)?"":"Z")).toLocaleString()
}
function Notice({error}){
  return <div className="vbBox">{file?<a href="http://127.0.0.1:8765/">Open local dashboard for live data ↗</a>:error?"Local data unavailable. Check the dashboard service and SQLite database.":"Reading local data…"}</div>
}
function Feed({full=false}){
  const [paused,pause]=useState(false)
  const [ok,show]=useState(false)
  useEffect(()=>{
    if(file||paused)return
    let live=true,timer,old
    const image=document.createElement("img")
    const controller=new AbortController()
    async function next(){
      try{
        const r=await fetch("/api/frame.jpg",{cache:"no-store",signal:controller.signal})
        if(!r.ok)throw Error()
        const blob=await r.blob()
        if(!live)return
        if(old)URL.revokeObjectURL(old)
        old=URL.createObjectURL(blob)
        image.src=old
        await image.decode()
        if(live)show(old)
      }catch{if(live)show(false)}
      finally{if(live)timer=setTimeout(next,old?220:1500)}
    }
    next()
    return ()=>{live=false;controller.abort();clearTimeout(timer);if(old)URL.revokeObjectURL(old)}
  },[paused])
  return <section className="vbBox"><div className="vbHead"><h2>Camera</h2>{full?<button onClick={()=>{show(false);pause(!paused)}}>{paused?"Resume preview":"Pause preview"}</button>:<Link to="/camera">Expand ↗</Link>}</div>
    <div className="vbFeed">{ok?<><img alt="Robot camera" src={ok}/><b>LIVE</b></>:<div><CameraOff size={28}/><p>{paused?"Preview paused":"No current camera frame"}</p></div>}</div>
  </section>
}
export function LiveCamera(){
  return <div className="vb"><h1>Live camera</h1>{file?<Notice/>:<Feed full/>}<p>Pausing the preview does not stop plant identification.</p></div>
}
function Events({rows}){
  return rows.length?rows.map(r=><div className="vbLine" key={r.kind+r.id}>
      <div><strong>{r.aruco_id==null?"No tag":"#"+r.aruco_id} · {r.scientific_name||"Unknown plant"}</strong><small>{stamp(r.stamp)}</small></div>
      <div><strong>{r.kind} {r.outcome||""}</strong><small>{[r.moisture!=null?r.moisture+"%":r.raw!=null?"ADC "+r.raw:null,r.after_pct!=null?"→ "+r.after_pct+"%":null,r.ml!=null?r.ml+" mL":null,r.reason].filter(Boolean).join(" · ")}</small></div>
  </div>):<p>No matching records yet.</p>
}
export function History(){
  const [page,setPage]=useState(0),[tag,setTag]=useState(""),[kind,setKind]=useState("")
  const {data,error}=useData("/api/history?"+new URLSearchParams({page,tag,kind}))
  return <div className="vb"><h1>Growth &amp; History</h1><p>Recorded events · local time · newest first</p>
    <div className="vbHead"><select aria-label="Event type" value={kind} onChange={e=>{setKind(e.target.value);setPage(0)}}><option value="">All events</option>{["Reading","Watering","Identified"].map(x=><option key={x}>{x}</option>)}</select>
    <select aria-label="Pot" value={tag} onChange={e=>{setTag(e.target.value);setPage(0)}}><option value="">All pots</option>{Array.from({length:50},(_,i)=><option key={i} value={i}>ArUco #{i}</option>)}</select></div>
    {data?<section className="vbBox"><Events rows={data.rows}/><div className="vbHead"><button disabled={!page} onClick={()=>setPage(page-1)}>Previous</button>Page {page+1}<button disabled={!data.more} onClick={()=>setPage(page+1)}>Next</button></div></section>:<Notice error={error}/>}</div>
}
function Resources({water,volts}){
  return <section className="vbBox"><h2>Robot resources</h2><p>Water tank</p><strong>{water===null?"No reading":water.toFixed(1)+"%"}</strong>
    {water!==null&&<progress max="100" value={water}/>}<p>Battery voltage</p><strong>{volts===null?"No reading":volts.toFixed(2)+" V"}</strong>
    <p>Readings expire when the Mega stops sending data.</p></section>
}
export default function Dashboard({ros,alertsOnly=false}){
  const {data:d,error}=useData("/api/summary")
  const history=useData("/api/history")
  const water=useTelemetry(ros,"water_level"),volts=useTelemetry(ros,"battery_v")
  const heading=alertsOnly?"Alerts & System":"Dashboard"
  if(!d)return <div className="vb"><h1>{heading}</h1><Notice error={error}/></div>
  const alerts=[...d.alerts]
  const add=(kind,reason)=>alerts.push({kind,reason})
  if(!ros)add("ROS 2","Robot bridge disconnected")
  else if(water===null||volts===null)add("Mega","Waiting for fresh telemetry")
  if(water!==null&&water<=15)add("Water tank","Low water · 15% warning threshold")
  if(!d.camera)add("Camera","No fresh frame in the last 3 seconds")
  if(!d.profiles)add("Irrigation","No watering profiles configured")
  if(alertsOnly)return <div className="vb"><h1>{heading}</h1><p>Current warnings, pending identifications and latest unresolved watering failures.</p>
    <section className="vbBox">{alerts.length?alerts.map((a,i)=><div className="vbLine" key={i}><div><strong>{a.kind} {a.aruco_id!=null?"#"+a.aruco_id:""}</strong><small>{stamp(a.stamp)}</small></div><div>{a.reason}</div></div>):"No active alerts"}</section>
    <Resources water={water} volts={volts}/></div>
  return <div className="vb"><h1>{heading}</h1><p>Local records · refreshed every 3 seconds</p>
    <div className="vbStats">{[[Sprout,"Registered pots",d.pots,"/plants"],[ScanLine,"Soil readings",d.readings,"/history"],[Droplets,"Water delivered",Number(d.volume.toFixed(1))+" mL","/history"],[TriangleAlert,"Active alerts",alerts.length,"/alerts"]].map(([Icon,k,v,to])=><Link key={k} to={to} className="vbBox"><div className="vbHead"><Icon size={20}/><ArrowUpRight size={16}/></div><strong>{v}</strong><small>{k}</small></Link>)}</div>
    <div className="vbGrid"><Feed/><Resources water={water} volts={volts}/></div>
    <section className="vbBox"><div className="vbHead"><h2>Recent activity</h2><Link to="/history">View all ↗</Link></div>{history.data?<Events rows={history.data.rows.slice(0,4)}/>:<Notice error={history.error}/>}</section>
    <p>{d.species} species in catalog · {d.cycles} completed waterings</p></div>
}
