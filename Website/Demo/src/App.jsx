import {
  HashRouter,
  Routes,
  Route,
} from "react-router-dom";

import Mission from "./mission/Mission.jsx";
import Sidebar from "./comps/Sidebar.jsx";
import Control from "./comps/Control.jsx";
import Plants from "./comps/Plants.jsx";
import Dashboard from "./comps/Dashboard.jsx";
import useRobot from "./comps/useRobot.js";

function Placeholder({ title }) {
  return (
    <div style={{ padding: "32px" }}>
      <h1>{title}</h1>
      <p>Welcome to the ViraBot {title} page.</p>
    </div>
  );
}

function AppLayout() {
  const { status, topic } = useRobot();

  return (
    <div className="app-layout">

      <Sidebar status={status} />

      <main className="app-main">
        <Routes>
          <Route path="/mission" element={<Mission />} />

          <Route 
            path="/" 
            element={<Dashboard ros={topic?.ros} />} 
          />

          <Route
            path="/greenhouse"
            element={<Placeholder title="Greenhouse Map" />}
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
            element={<Placeholder title="Growth & History" />}
          />

          <Route
            path="/alerts"
            element={<Placeholder title="Alerts & System" />}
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
