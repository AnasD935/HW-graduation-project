import { useEffect, useState } from "react";
import { Sprout, Droplets, Clock, RefreshCw } from "lucide-react";
import "./Plants.css";

const local = "http://127.0.0.1:8765/#/plants";
const fileMode = location.protocol === "file:";
function stamp(s) {
  if (!s) return "No record";
  const d = new Date(s.replace(" ","T") + (/(Z|[+-]\d\d:\d\d)$/.test(s)?"":"Z"));
  return isNaN(d) ? s : d.toLocaleString(undefined,{dateStyle:"medium",timeStyle:"short"});
}

export default function Plants() {
  const [pots,setPots] = useState(null);
  const [error,setError] = useState(false);
  const [refresh,setRefresh] = useState(0);
  useEffect(()=>{
    if (fileMode) return;
    let live=true, timer;
    const controller=new AbortController();
    async function load() {
      try {
        const res=await fetch("/api/plants",{cache:"no-store",signal:controller.signal});
        if (!res.ok) throw Error();
        const data=await res.json();
        if (!Array.isArray(data)) throw Error();
        if (live) {setPots(data);setError(false);}
      } catch {
        if (live) setError(true);
      } finally {
        if (live) timer=setTimeout(load,3000);
      }
    }
    load();
    return ()=>{live=false;clearTimeout(timer);controller.abort();};
  },[refresh]);
  return <section className="pot-page">
    <header><div><h1>Plants &amp; Care</h1>
      <p>{fileMode ? "Local database" : error ? "Database unavailable" : pots ? pots.length+" registered pots · Updates every 3 seconds" : "Reading database…"}</p></div>
      {!fileMode && <button onClick={()=>setRefresh(n=>n+1)}><RefreshCw size={15}/> Refresh</button>}
    </header>
    {fileMode ? <div className="pot-empty"><Sprout size={44}/><h2>View your registered plants</h2><a href={local}>Open live dashboard</a></div>
    : error ? <div className="pot-empty">Cannot read ViraBot. Open “Open ViraBot.cmd” on the laptop.</div>
    : pots?.length===0 ? <div className="pot-empty"><Sprout size={46}/><h2>No pots registered yet</h2><p>Identify a plant with its ArUco marker. It will appear here automatically.</p></div>
    : <div className="pot-grid">{pots?.map(p=><article key={p.aruco_id}>
      <div className="pot-id"><Sprout size={20}/> ArUco #{p.aruco_id}</div>
      <h2>{p.scientific_name}</h2><p lang="ar" dir="auto">{p.local_name_ar}</p>
      <div className="pot-metric"><Droplets size={18}/> Soil moisture</div>
      <strong>{p.moisture_pct!=null ? p.moisture_pct+"%" : p.raw_adc!=null ? "Raw ADC "+p.raw_adc : "No reading"}</strong>
      {p.moisture_pct!=null && <meter min="0" max="100" value={p.moisture_pct}/>}
      <small>{p.measured_at_utc && stamp(p.measured_at_utc)}</small>
      <div className="pot-metric"><Clock size={18}/> Last watered</div>
      <strong>{stamp(p.logged_at_utc)}</strong>
      <small>{p.water_delivered_ml!=null && p.water_delivered_ml+" mL"}</small>
    </article>)}</div>}
  </section>;
}
