import { useEffect, useState } from "react";
import { Topic } from "roslib";

import {
  Sprout,
  ScanLine,
  Droplets,
  TriangleAlert,
  Battery,
  Droplet,
} from "lucide-react";

import "./Dashboard.css";

export default function Dashboard({ ros }) {
  const [waterReading, setWaterReading] = useState(null);
  const waterLevel = waterReading && waterReading.ros === ros ? waterReading.level : null;

  useEffect(() => {
    if (!ros) return;

    const waterTopic = new Topic({
      ros,
      name: "/virabot/water_level",
      messageType: "std_msgs/msg/Float32",
    });

    let expiry;
    function handleWaterLevel(message) {
      if (Number.isFinite(message.data)) {
        const level = Math.max(0, Math.min(100, message.data));
        clearTimeout(expiry);
        expiry=setTimeout(clearWaterLevel,2500);
        setWaterReading({ ros, level });
      }
    }

    function clearWaterLevel() {
      setWaterReading(null);
    }

    ros.on("close", clearWaterLevel);
    waterTopic.subscribe(handleWaterLevel);
    return () => {
      clearTimeout(expiry);
      waterTopic.unsubscribe(handleWaterLevel);
      ros.off("close", clearWaterLevel);
    };
  }, [ros]);

  // ==================== ROBOT DATA ====================
  // Temporary values until connected to ROS 2

  const [volts,setVolts] = useState(null);

  useEffect(() => {
    if (!ros) return;
    const t = new Topic({ros,name:"/virabot/battery_v",messageType:"std_msgs/msg/Float32"});
    let expiry;
    t.subscribe(({data})=>{
      clearTimeout(expiry);
      setVolts({ros,data});
      expiry=setTimeout(()=>setVolts(null),2500);
    });
    return ()=>{clearTimeout(expiry);t.unsubscribe();};
  },[ros]);

  const totalPlants = 27;
  const scannedPlants = 15;
  const activeAlerts = 2;

  const currentWall = 2;
  const currentShelf = 2;
  const currentPlant = "B3";

  // ==================== HISTORY ====================

  const [historyType, setHistoryType] =
    useState("scans");

  const historyData = {
    scans: [18, 23, 15, 27, 24, 19, 15],
    watering: [8, 12, 5, 14, 10, 7, 4],
  };

  const wateredToday = historyData.watering[6];

  const currentHistory = historyData[historyType];

  const days = Array.from({ length: 7 }, (_, index) => {
    const date = new Date();

    date.setDate(date.getDate() - (6 - index));

    return index === 6
      ? "Today"
      : date.toLocaleDateString("en", {
          weekday: "short",
        });
  });

  // ==================== PROGRESS ====================

  const progress =
    totalPlants > 0
      ? Math.round((scannedPlants / totalPlants) * 100)
      : 0;

  // ==================== RECENT ACTIVITIES ====================

  const activities = [
    {
      time: "10:42 AM",
      text: "Started scanning Wall 2",
      type: "scan",
    },
    {
      time: "10:39 AM",
      text: "Watered plant A2",
      type: "water",
    },
    {
      time: "10:32 AM",
      text: "Completed Wall 1 inspection",
      type: "success",
    },
    {
      time: "10:24 AM",
      text: "Robot connected successfully",
      type: "success",
    },
  ];

  // ==================== OVERVIEW CARDS ====================

  const cards = [
    {
      title: "Total Plants",
      value: totalPlants,
      color: "green",
      icon: Sprout,
    },
    {
      title: "Plants Scanned",
      value: `${scannedPlants}/${totalPlants}`,
      color: "green",
      icon: ScanLine,
    },
    {
      title: "Watered Today",
      value: wateredToday,
      color: "blue",
      icon: Droplets,
    },
    {
      title: "Active Alerts",
      value: activeAlerts,
      color: "orange",
      icon: TriangleAlert,
    },
  ];

  // ==================== BATTERY COLOR ====================

  const batteryColor = "#427383";

  // ==================== COMPONENT ====================

  return (
    <div className="dashboard-page">

      {/* ==================== HEADER ==================== */}

      <div className="dashboard-header">

        <div>
          <h1>Dashboard</h1>

          <p>Welcome back to ViraBot</p>
        </div>

        <div className="dashboard-system">
          Demo Data
        </div>

      </div>

      {/* ==================== TOP CARDS ==================== */}

      <div className="dashboard-overview">

        {cards.map((card) => {
          const Icon = card.icon;

          return (
            <div
              className="dashboard-stat"
              key={card.title}
            >
              <div
                className={`dashboard-icon ${card.color}`}
              >
                <Icon
                  size={25}
                  strokeWidth={1.8}
                />
              </div>

              <div className="dashboard-stat-info">
                <span>{card.title}</span>

                <h2>{card.value}</h2>
              </div>
            </div>
          );
        })}

      </div>

      {/* ==================== MAIN CONTENT ==================== */}

      <div className="dashboard-content">

        {/* ==================== ROBOT PANEL ==================== */}

        <div className="dashboard-panel robot-panel">

          <div className="dashboard-panel-heading">
            <h2>ViraBot</h2>
          </div>

          {/* Water Tank and Battery */}

          <div className="robot-resources">

            {/* Water Tank */}

            <div className="resource-item">

              <div className="resource-heading">

                <div className="resource-name">
                  <Droplet
                    size={18}
                    strokeWidth={1.8}
                  />

                  Water Tank
                </div>

                <strong>{waterLevel === null ? "No reading" : `${Math.round(waterLevel)}%`}</strong>

              </div>

              <div className="resource-track">

                <div
                  className="resource-fill water-fill"
                  style={{
                    width: `${waterLevel ?? 0}%`,
                  }}
                />

              </div>

            </div>

            {/* Battery */}

            <div className="resource-item">

              <div className="resource-heading">

                <div className="resource-name battery-name">

                  <Battery
                    size={20}
                    strokeWidth={1.8}
                    style={{
                      stroke: batteryColor,
                    }}
                  />

                  Battery
                </div>

                <strong
                  style={{
                    color: batteryColor,
                  }}
                >
                  {volts?.ros === ros && volts ? volts.data.toFixed(2)+" V" : "No reading"}
                </strong>

              </div>



            </div>

          </div>

          {/* Robot Drawing */}

          <div className="robot-illustration">

            <RobotSide
              waterLevel={waterLevel ?? 0}

            />

          </div>

        </div>

        {/* ==================== ROBOT ACTIVITY ==================== */}

        <div className="dashboard-panel activity-panel">

          <div className="dashboard-panel-heading">

            <h2>Robot Activity</h2>

            <span className="activity-badge">
              In Progress
            </span>

          </div>

          {/* Current Task */}

          <div className="current-task">

            <div className="task-heading">

              <h3>Scanning Plants</h3>

              <span>{progress}%</span>

            </div>

            <p>
              Wall {currentWall} · Shelf {currentShelf}
              {" "}· Plant {currentPlant}
            </p>

            {/* Progress Bar */}

            <div className="task-track">

              <div
                className="task-fill"
                style={{
                  width: `${progress}%`,
                }}
              />

            </div>

            <div className="task-description">
              {scannedPlants} of {totalPlants} plants inspected
            </div>

          </div>

          <div className="activity-divider"></div>

          {/* Recent Activity */}

          <h3 className="recent-title">
            Recent Activity
          </h3>

          <div className="recent-activities">

            {activities.map((activity, index) => (
              <div
                className="activity-row"
                key={index}
              >

                <div
                  className={`activity-dot ${activity.type}`}
                />

                <span className="activity-text">
                  {activity.text}
                </span>

                <span className="activity-time">
                  {activity.time}
                </span>

              </div>
            ))}

          </div>

        </div>

        {/* ==================== HISTORY ==================== */}

        <div className="dashboard-panel history-panel">

          <div className="dashboard-panel-heading">

            <h2>Activity History</h2>

            <select
              value={historyType}
              onChange={(event) =>
                setHistoryType(event.target.value)
              }
              className="history-selector"
              aria-label="Select activity history"
            >
              <option value="scans">
                Scans
              </option>

              <option value="watering">
                Watering
              </option>
            </select>

          </div>

          <p className="history-description">
            Last 7 days
          </p>

          {/* History Chart */}

          <div className="history-chart">

            {currentHistory.map((value, index) => (
              <div
                className="history-column"
                key={index}
              >

                <div className="history-bar-container">

                  <div
                    className={`history-bar ${
                      historyType === "watering"
                        ? "water-bar"
                        : "scan-bar"
                    }`}
                    style={{
                      height: `${
                        (value /
                          Math.max(...currentHistory, 1)) *
                        85
                      }%`,
                    }}
                    title={`${days[index]}: ${value}`}
                  >

                    <span>{value}</span>

                  </div>

                </div>

                <div className="history-day">
                  {days[index]}
                </div>

              </div>
            ))}

          </div>

        </div>

      </div>

    </div>
  );
}

/* =====================================================
   VIRABOT SIDE VIEW
===================================================== */

function RobotSide({ waterLevel }) {

  const waterHeight = (waterLevel / 100) * 74;

  const batteryColor = "#427383";

  return (
    <svg
      viewBox="0 0 360 350"
      className="virabot-drawing"
      role="img"
      aria-label="ViraBot side view"
    >

      {/* ==================== GRADIENTS ==================== */}

      <defs>

        <linearGradient
          id="robotWater"
          x1="0%"
          y1="0%"
          x2="0%"
          y2="100%"
        >
          <stop
            offset="0%"
            stopColor="#81d9f5"
          />

          <stop
            offset="100%"
            stopColor="#389fcf"
          />
        </linearGradient>

        <linearGradient id="robotMetal">

          <stop
            offset="0%"
            stopColor="#829592"
          />

          <stop
            offset="50%"
            stopColor="#dce6e4"
          />

          <stop
            offset="100%"
            stopColor="#8b9f9b"
          />

        </linearGradient>

      </defs>

      {/* ==================== GROUND SHADOW ==================== */}

      <ellipse
        cx="187"
        cy="329"
        rx="144"
        ry="6"
        fill="#25433a"
        opacity="0.12"
      />

      {/* ==================== VERTICAL FRAME ==================== */}

      <rect
        x="86"
        y="50"
        width="26"
        height="216"
        rx="4"
        fill="#26363c"
      />

      <rect
        x="91"
        y="52"
        width="5"
        height="205"
        rx="2"
        fill="#506168"
      />

      {/* ==================== LEAD SCREW ==================== */}

      <rect
        x="124"
        y="52"
        width="8"
        height="207"
        fill="url(#robotMetal)"
      />

      <path
        d="M128 52V260"
        stroke="#758986"
        strokeWidth="6"
        strokeDasharray="2 4"
      />

      {/* ==================== STEPPER MOTOR ==================== */}

      <rect
        x="88"
        y="12"
        width="49"
        height="41"
        rx="5"
        fill="#a5b4b2"
      />

      <rect
        x="88"
        y="18"
        width="49"
        height="28"
        rx="2"
        fill="#28383d"
      />

      {/* Motor Mount */}

      <rect
        x="79"
        y="51"
        width="67"
        height="12"
        rx="4"
        fill="#ff8b33"
      />

      <circle
        cx="87"
        cy="57"
        r="2"
        fill="#d7651e"
      />

      <circle
        cx="138"
        cy="57"
        r="2"
        fill="#d7651e"
      />

      {/* ==================== WATER TUBE ==================== */}

      <path
        d="M129 143C192 143 144 238 208 238"
        stroke="#468689"
        strokeWidth="7"
        fill="none"
      />

      <path
        d="M129 142C192 142 144 237 208 237"
        stroke="#a7dad2"
        strokeWidth="3"
        fill="none"
      />

      {/* ==================== WATERING NOZZLE ==================== */}

      <path
        d="M24 148V140H84"
        fill="none"
        stroke="#52676a"
        strokeWidth="5"
        strokeLinecap="round"
      />

      <rect
        x="60"
        y="133"
        width="24"
        height="14"
        rx="3"
        fill="#263b42"
      />

      {/* ==================== MOVING PLATFORM ==================== */}

      <rect
        x="77"
        y="124"
        width="65"
        height="37"
        rx="5"
        fill="#ec7026"
      />

      <rect
        x="77"
        y="124"
        width="57"
        height="32"
        rx="5"
        fill="#ff963c"
      />

      <circle
        cx="88"
        cy="140"
        r="3"
        fill="#34464a"
      />

      <circle
        cx="123"
        cy="140"
        r="3"
        fill="#34464a"
      />

      {/* ==================== WATER TANK ==================== */}

      <rect
        x="193"
        y="170"
        width="94"
        height="95"
        rx="13"
        fill="#effafa"
        stroke="#78a4a3"
        strokeWidth="3"
      />

      {/* Dynamic water level */}

      <rect
        x="201"
        y={255 - waterHeight}
        width="78"
        height={waterHeight}
        rx="5"
        fill="url(#robotWater)"
        className="robot-water-level"
      />

      {/* Reflection */}

      <path
        d="M207 190V241"
        stroke="white"
        opacity="0.65"
        strokeWidth="4"
        strokeLinecap="round"
      />

      {/* Measurement lines */}

      <path
        d="
          M267 194H279
          M270 209H279
          M267 224H279
          M270 239H279
        "
        stroke="#35768a"
        strokeWidth="2"
      />

      {/* Tank cap */}

      <rect
        x="222"
        y="161"
        width="36"
        height="10"
        rx="3"
        fill="#263b42"
      />

      {/* ==================== BOTTOM SUPPORT ==================== */}

      <rect
        x="72"
        y="249"
        width="76"
        height="17"
        rx="4"
        fill="#ff8b33"
      />

      {/* ==================== CHASSIS ==================== */}

      <rect
        x="55"
        y="262"
        width="259"
        height="42"
        rx="9"
        fill="#263b42"
      />

      <rect
        x="50"
        y="258"
        width="267"
        height="9"
        rx="4"
        fill="#8caba9"
      />

      {/* Front Sensor */}

      <rect
        x="45"
        y="272"
        width="12"
        height="16"
        rx="3"
        fill="#657f80"
      />

      {/* ==================== VIRABOT LOGO ==================== */}

      <rect
        x="134"
        y="269"
        width="104"
        height="30"
        rx="5"
        fill="#f6fbf9"
      />

      <text
        x="186"
        y="290"
        textAnchor="middle"
        fontFamily="Segoe UI, sans-serif"
        fontWeight="700"
        fontSize="18"
        fill="#38854b"
      >
        ViraBot
      </text>

      {/* ==================== BATTERY ==================== */}

      <rect
        x="151"
        y="228"
        width="34"
        height="18"
        rx="3"
        stroke="#516765"
        strokeWidth="2"
        fill="#ffffff"
      />

      <rect
        x="185"
        y="234"
        width="3"
        height="6"
        rx="1"
        fill="#516765"
      />

      <rect
        x="154"
        y="231"
        width={0}
        height="12"
        rx="2"
        fill={batteryColor}
      />

      {/* ==================== MECANUM WHEELS ==================== */}

      {[94, 277].map((x) => (
        <g
          key={x}
          transform={`translate(${x} 298)`}
        >

          <circle
            r="32"
            fill="#13b7b2"
          />

          {/* Wheel Rollers */}

          {Array.from({ length: 10 }, (_, index) => (
            <rect
              key={index}
              transform={`rotate(${index * 36})`}
              x="-8"
              y="-34"
              width="16"
              height="10"
              rx="4"
              fill="#2b3d42"
            />
          ))}

          {/* Wheel Center */}

          <circle
            r="17"
            fill="#263b42"
          />

          <circle
            r="9"
            fill="#b9d5cf"
          />

          <circle
            r="4"
            fill="#536869"
          />

        </g>
      ))}

    </svg>
  );
}
