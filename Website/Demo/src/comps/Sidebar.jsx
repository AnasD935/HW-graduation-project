import { NavLink } from "react-router-dom";

import viraBotLogo from "../assets/ViraBotLogo.png";

import {
  SlidersHorizontal,
  Route,
  LayoutDashboard,
  Camera,
  Leaf,
  Bot,
  ChartNoAxesCombined,
  Bell,
  Wifi,
  WifiOff,
} from "lucide-react";

import "./SidebarStyle.css";

const navItems = [
  {
    title: "Dashboard",
    path: "/",
    icon: LayoutDashboard,
  },
  {
    title: "Mission Control", path:"/pilot", icon:Route,
  },
  {
    title: "Webots Navigation", path:"/webots", icon:Route,
  },
  {
    title: "2D Simulation", path:"/mission", icon:Route,
  },
  {
    title: "Live Camera",
    path: "/camera",
    icon: Camera,
  },
  {
    title: "Plants & Care",
    path: "/plants",
    icon: Leaf,
  },
  {
    title: "Calibration", path:"/calibration", icon:SlidersHorizontal,
  },
  {
    title: "Robot Control",
    path: "/control",
    icon: Bot,
  },
  {
    title: "Growth & History",
    path: "/history",
    icon: ChartNoAxesCombined,
  },
  {
    title: "Alerts & System",
    path: "/alerts",
    icon: Bell,
  },
];

export default function Sidebar({ status = "Connecting" }) {
  return (
    <aside className="sidebar">

      {/* Logo */}

      <div className="sidebar-header">
        <img
          src={viraBotLogo}
          alt="ViraBot Logo"
          className="logo"
        />
      </div>

      {/* Navigation */}

      <div className="sidebar-section">
        <span className="section-label">
          MAIN MENU
        </span>

        <nav className="sidebar-nav">
          {navItems.map((item) => {
            const Icon = item.icon;

            return (
              <NavLink
                key={item.path}
                to={item.path}
                end={item.path === "/"}
                title={item.title}
                aria-label={item.title}
                className={({ isActive }) =>
                  `nav-link ${isActive ? "active" : ""}`
                }
              >
                <Icon size={20} strokeWidth={1.8} />

                <span>{item.title}</span>
              </NavLink>
            );
          })}
        </nav>
      </div>

      {/* Robot Connection */}

      <div className="sidebar-bottom">

        <div
          className={`connection-status ${status.toLowerCase()}`}
          title={`ROS 2: ${status}`}
          role="status"
          aria-label={`ROS 2 connection: ${status}`}
        >
          <span className="status-dot"></span>

          <div>
            <span className="status-title">
              Robot connection
            </span>

            <span className="status-subtitle">
              {status}
            </span>
          </div>

          {status === "Disconnected" ? (
            <WifiOff size={19} />
          ) : (
            <Wifi size={19} />
          )}
        </div>

        <div className="sidebar-footer">
          ViraBot © 2026
        </div>

      </div>
    </aside>
  );
}