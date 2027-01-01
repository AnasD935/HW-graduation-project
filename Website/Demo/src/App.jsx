import Pilot from "./comps/Pilot.jsx";
import Webots from "./comps/Webots.jsx";
import {
  HashRouter,
  Routes,
  Route,
} from "react-router-dom";

import Mission from "./mission/Mission.jsx";
import Calibration from "./comps/Calibration.jsx";
import Sidebar from "./comps/Sidebar.jsx";
import Control from "./comps/Control.jsx";
import Plants from "./comps/Plants.jsx";
import Dashboard, { LiveCamera, History } from "./comps/Dashboard.jsx";
import useRobot from "./comps/useRobot.js";

function AppLayout() {
  const { status, topic } = useRobot();

  return (
    <div className="app-layout">

      {!window.__simulationOnly && <Sidebar status={status} />}

      <main className="app-main">
        <Routes>
          <Route path="/pilot" element={<Pilot ros={topic?.ros} />} />
          <Route path="/webots" element={<Webots />} />
          <Route path="/calibration" element={<Calibration ros={topic?.ros} />} />
          <Route path="/mission" element={<Mission />} />

          <Route 
            path="/" 
            element={<Dashboard ros={topic?.ros} />} 
          />

          <Route
            path="/camera"
            element={<LiveCamera />}
          />

          <Route
            path="/plants"
            element={<Plants />}
          />

          <Route
            path="/control"
            element={
              <div
                style={{
                  display: "flex",
                  justifyContent: "center",
                  alignItems: "center",
                  minHeight: "100%",
                }}
              >
                <Control topic={topic} />
              </div>
            }
          />

          <Route
            path="/history"
            element={<History />}
          />

          <Route
            path="/alerts"
            element={<Dashboard ros={topic?.ros} alertsOnly />}
          />

        </Routes>
      </main>

    </div>
  );
}

export default function App() {
  return (
    <HashRouter>
      <AppLayout />
    </HashRouter>
  );
}
