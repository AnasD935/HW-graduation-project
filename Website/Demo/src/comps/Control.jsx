
import { useEffect, useRef, useState } from "react";
import * as ROSLIB from "roslib";
import "./ControlStyle.css";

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

          {/* Forward */}
          <button
            type="button"
            className="control-button top"
            onClick={() => handleCommand("forward")}
            disabled={!connected}
            title="Forward"
          >
            ↑
          </button>

          {/* Turn Left */}
          <button
            type="button"
            className="control-button turn-left"
            onClick={() => handleCommand("left")}
            disabled={!connected}
            title="Turn Left"
          >
            ↶
          </button>

          {/* Stop */}
          <button
            type="button"
            className="control-button stop-button"
            onClick={() => handleCommand("stop")}
            disabled={!connected}
            title="Stop Wheels"
          >
            ■
          </button>

          {/* Turn Right */}
          <button
            type="button"
            className="control-button turn-right"
            onClick={() => handleCommand("right")}
            disabled={!connected}
            title="Turn Right"
          >
            ↷
          </button>

          {/* Strafe Left */}
          <button
            type="button"
            className="control-button middle-left"
            onClick={() => handleCommand("strafe_left")}
            disabled={!connected}
            title="Strafe Left"
          >
            ←
          </button>

          {/* Backward */}
          <button
            type="button"
            className="control-button bottom"
            onClick={() => handleCommand("backward")}
            disabled={!connected}
            title="Backward"
          >
            ↓
          </button>

          {/* Strafe Right */}
          <button
            type="button"
            className="control-button middle-right"
            onClick={() => handleCommand("strafe_right")}
            disabled={!connected}
            title="Strafe Right"
          >
            →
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
            title="Arm Up"
          >
            ↑
          </button>

          <button
            type="button"
            className="control-button arm-down"
            onClick={() => handleCommand("arm_down")}
            disabled={!connected}
            title="Arm Down"
          >
            ↓
          </button>

          <button
            type="button"
            className="control-button arm-stop"
            onClick={() => handleCommand("arm_stop")}
            disabled={!connected}
            title="Stop Arm"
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
