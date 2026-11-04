
import {
  BrowserRouter,
  Routes,
  Route,
} from "react-router-dom";

import Sidebar from "./comps/Sidebar.jsx";
import Control from "./comps/Control.jsx";

function Placeholder({ title }) {
  return (
    <div style={{ padding: "32px" }}>
      <h1>{title}</h1>
      <p>Welcome to the ViraBot {title} page.</p>
    </div>
  );
}

function AppLayout() {
  return (
    <div style={{ display: "flex", minHeight: "100vh" }}>
      <Sidebar />

      <main style={{ flex: 1, backgroundColor: "#cccccc" }}>
        <Routes>
          <Route
            path="/"
            element={<Placeholder title="Dashboard" />}
          />

          <Route
            path="/greenhouse"
            element={<Placeholder title="Greenhouse Map" />}
          />

          <Route
            path="/plants"
            element={<Placeholder title="Plants & Care" />}
          />

          <Route
            path="/control"
            element={
              <div
                style={{
                  display: "flex",
                  justifyContent: "center",
                  alignItems: "center",
                  minHeight: "100vh",
                }}
              >
                <Control />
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
    <BrowserRouter>
      <AppLayout />
    </BrowserRouter>
  );
}
