
import { NavLink } from "react-router-dom";
import viraBotLogo from "../assets/ViraBotLogo.png";
import {
  Sprout,
  LayoutDashboard,
  Map,
  Leaf,
  Bot,
  ChartNoAxesCombined,
  Bell,
  Wifi,
} from "lucide-react";

import "./SidebarStyle.css";

const navItems = [
  {
    title: "Dashboard",
    path: "/",
    icon: LayoutDashboard,
  },
  {
    title: "Greenhouse Map",
    path: "/greenhouse",
    icon: Map,
  },
  {
    title: "Plants & Care",
    path: "/plants",
    icon: Leaf,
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

export default function Sidebar() {
  return (
    <aside className="sidebar">
    <div className="sidebar-header">
        <img src={viraBotLogo} alt="ViraBot Logo" className="logo" />
    </div>

      <div className="sidebar-section">
        <span className="section-label">MAIN MENU</span>

        <nav className="sidebar-nav">
          {navItems.map((item) => {
            const Icon = item.icon;

            return (
              <NavLink
                key={item.path}
                to={item.path}
                end={item.path === "/"}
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

      <div className="sidebar-bottom">
        <div className="connection-status">
          <span className="status-dot" />
          <div>
            <span className="status-title">Robot connection</span>
            <span className="status-subtitle">
              Status indicator demo
            </span>
          </div>
          <Wifi size={18} />
        </div>

        <div className="sidebar-footer">
          ViraBot © 2026
        </div>
      </div>
    </aside>
  );
}
