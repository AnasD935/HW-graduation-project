
import { useEffect, useRef, useState } from "react";
import * as ROSLIB from "roslib";
import "./ControlStyle.css";

const directions = [
  { label: "↑", command: "forward", className: "top" },
  { label: "←", command: "left", className: "middle-left" },
  { label: "→", command: "right", className: "middle-right" },
  { label: "↓", command: "backward", className: "bottom" },
];

export default function Control() {
  const rosRef = useRef(null);
  const topicRef = useRef(null);

  const [connected, setConnected] = useState(false);
  const [currentCommand, setCurrentCommand] = useState("stop");
  const [armCommand, setArmCommand] = useState("stop");
  const [error, setError] = useState("");

  // ==================== ROS CONNECTION ====================

  useEffect(() => {
    const ros = new ROSLIB.Ros({
      url: "ws://localhost:9090",
    });

    rosRef.current = ros;

    ros.on("connection", () => {
      console.log("Connected to ROS 2!");
      setConnected(true);
      setError("");

      topicRef.current = new ROSLIB.Topic({
        ros,
        name: "/virabot/cmd",
        messageType: "std_msgs/msg/String",
      });
    });

    ros.on("error", (err) => {
      console.error("ROS connection error:", err);
      setConnected(false);
      topicRef.current = null;
      setError("Could not connect to ROS 2.");
    });

    ros.on("close", () => {
      setConnected(false);
      topicRef.current = null;
      console.log("ROS connection closed");
    });

    return () => {
      topicRef.current = null;
      ros.close();
      rosRef.current = null;
    };
  }, []);

  // ==================== SEND ROS COMMAND ====================

  function handleCommand(command) {
    if (!connected || !topicRef.current) {
      setError("ROS 2 is not connected.");
      return;
    }

    try {
      topicRef.current.publish({
        data: command,
      });

      setError("");
      console.log("Published ROS command:", command);

      // Update wheel status
      if (
        [
          "forward",
          "backward",
          "left",
          "right",
          "strafe_left",
          "strafe_right",
          "stop",
        ].includes(command)
      ) {
        setCurrentCommand(command);
      }

      // Update arm status
      if (["arm_up", "arm_down", "arm_stop"].includes(command)) {
        setArmCommand(command.replace("arm_", ""));
      }

    } catch (err) {
      console.error("Failed to publish command:", err);
      setError("Failed to send the command.");
    }
  }

  // ==================== COMPONENT ====================

  return (
    <section className="control-panel">

      <h2>Robot Control</h2>

      <p className="control-description">
        Control ViraBot's movement and arm
      </p>

      <p className="ros-status">
        ROS 2: {connected ? "Connected" : "Disconnected"}
      </p>

      {/* ==================== WHEEL CONTROL ==================== */}

      <div className="wheel-control">

        <h3>Robot Movement</h3>

        <div className="control-grid">

          {directions.map((direction) => (
            <button
              key={direction.command}
              type="button"
              className={`control-button ${direction.className}`}
              onClick={() => handleCommand(direction.command)}
              disabled={!connected}
              aria-label={direction.command}
              title={direction.command}
            >
              {direction.label}
            </button>
          ))}

          <button
            type="button"
            className="control-button stop-button"
            onClick={() => handleCommand("stop")}
            disabled={!connected}
            aria-label="Stop wheels"
            title="Stop wheels"
          >
            ■
          </button>

        </div>

        {/* Sideways movement */}

        <div className="strafe-controls">

          <button
            type="button"
            className="control-button"
            onClick={() => handleCommand("strafe_left")}
            disabled={!connected}
          >
            ↖ 
          </button>

          <button
            type="button"
            className="control-button"
            onClick={() => handleCommand("strafe_right")}
            disabled={!connected}
          >
            ↗
          </button>

        </div>

        <p className="control-current">
          Wheel command: {currentCommand}
        </p>

      </div>

      {/* ==================== ARM CONTROL ==================== */}

      <div className="arm-control">

        <h3>Arm Control</h3>

        <p className="control-description">
          Move the watering arm up and down
        </p>

        <div className="arm-buttons">

          <button
            type="button"
            className="control-button arm-up"
            onClick={() => handleCommand("arm_up")}
            disabled={!connected}
          >
            ↑ 
          </button>

          <button
            type="button"
            className="control-button arm-down"
            onClick={() => handleCommand("arm_down")}
            disabled={!connected}
          >
            ↓ 
          </button>

          <button
            type="button"
            className="control-button stop-button"
            onClick={() => handleCommand("arm_stop")}
            disabled={!connected}
          >
            ■
          </button>

        </div>

        <p className="control-current">
          Arm command: {armCommand}
        </p>

      </div>

      {/* ==================== ERRORS ==================== */}

      {error && (
        <p className="control-error" role="alert">
          {error}
        </p>
      )}

    </section>
  );
}
