import { useState } from "react";
import "./ControlStyle.css";

export default function Control({ topic }) {
  const connected = Boolean(topic);

  const [currentCommand, setCurrentCommand] =
    useState("stop");

  const [armCommand, setArmCommand] =
    useState("stop");

  const [error, setError] = useState("");

  // ==================== SEND ROS COMMAND ====================

  function handleCommand(command) {
    if (!topic?.ros?.isConnected) {
      setError("ROS 2 is not connected.");
      return;
    }

    try {
      topic.publish({
        data: command,
      });

      setError("");

      console.log("Published ROS command:", command);

      // Update wheel command status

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

      // Update arm command status

      if (
        [
          "arm_up",
          "arm_down",
          "arm_stop",
        ].includes(command)
      ) {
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
        Control ViraBot's movement, arm, and water pump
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

          {/* Stop Wheels */}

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
          Wheel command:{" "}
          {connected ? currentCommand : "Disconnected"}
        </p>

      </div>

      {/* ==================== ARM CONTROL ==================== */}

      <div className="arm-control">

        <h3>Arm Control</h3>

        <p className="control-description">
          Move the watering arm up and down
        </p>

        <div className="arm-buttons">

          {/* Arm Up */}

          <button
            type="button"
            className="control-button arm-up"
            onClick={() => handleCommand("arm_up")}
            disabled={!connected}
            title="Arm Up"
          >
            ↑
          </button>

          {/* Arm Down */}

          <button
            type="button"
            className="control-button arm-down"
            onClick={() => handleCommand("arm_down")}
            disabled={!connected}
            title="Arm Down"
          >
            ↓
          </button>

          {/* Stop Arm */}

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
          Arm command:{" "}
          {connected ? armCommand : "Disconnected"}
        </p>

      </div>

      {/* ==================== PUMP CONTROL ==================== */}

      <div className="pump-control">

        <h3>Water Pump</h3>

        <div className="pump-buttons">

          <button
            type="button"
            className="control-button pump-on"
            onClick={() => handleCommand("pump_on")}
            disabled={!connected}
          >
            ON
          </button>

          <button
            type="button"
            className="control-button pump-off"
            onClick={() => handleCommand("pump_off")}
            disabled={!connected}
          >
            OFF
          </button>

        </div>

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
