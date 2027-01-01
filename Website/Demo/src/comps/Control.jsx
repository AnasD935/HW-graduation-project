import { Topic } from "roslib";
import { useEffect, useRef, useState } from "react";
import "./ControlStyle.css";

export default function Control({ topic }) {
  const [currentCommand, setCurrentCommand] =
    useState("stop");

  const [armCommand, setArmCommand] =
    useState("stop");

  const [error, setError] = useState("");

  const [board, setBoard] = useState(null);
  const connected = Boolean(topic && board?.topic === topic);
  const timer = useRef(null);
  const [feedback, setFeedback] = useState("");
  useEffect(() => {
    if (!topic) return;
    let expiry;
    const stream = new Topic({ros:topic.ros,name:"/virabot/mega",messageType:"std_msgs/msg/String"});
    function release() {
      clearInterval(timer.current);
      timer.current = null;
      if (topic.ros.isConnected) topic.publish({data:"stop"});
      setCurrentCommand("stop");
      setArmCommand("stop");
    }
    stream.subscribe(({data}) => {
      if (/^ID VIRABOT_PI_1 [01]$/.test(data)) {
        setBoard({topic,pump:data.endsWith("1")});
        clearTimeout(expiry);
        expiry = setTimeout(() => { setBoard(null); release(); },2500);
      }
      if (/^(OK |ERR|FORWARD|EMERGENCY|SENS |Soil Moisture:)/.test(data)) setFeedback(data);
      if (/^(ERR|FORWARD|EMERGENCY)/.test(data) && timer.current !== null) release();
    });
    window.addEventListener("blur",release);
    document.addEventListener("visibilitychange",release);
    return () => {
      clearTimeout(expiry);
      release();
      stream.unsubscribe();
      window.removeEventListener("blur",release);
      document.removeEventListener("visibilitychange",release);
    };
  },[topic]);

  function releaseMotion() {
    handleCommand("stop");
  }

  function beginMotion(command) {
    if (!connected || timer.current !== null) return;
    handleCommand(command);
    timer.current = setInterval(() => handleCommand(command),120);
  }

  function hold(command) {
    return {
      style:{touchAction:"none"},
      onContextMenu:e=>e.preventDefault(),
      onPointerDown:e=>{
        if (!e.isPrimary || e.button !== 0) return;
        e.currentTarget.setPointerCapture(e.pointerId);
        beginMotion(command);
      },
      onPointerCancel:releaseMotion, onPointerUp:releaseMotion,
      onLostPointerCapture:releaseMotion,
      onKeyDown:e=>{if (!e.repeat && [" ","Enter"].includes(e.key)) beginMotion(command);},
      onKeyUp:releaseMotion, onBlur:releaseMotion,
    };
  }

  // ==================== SEND ROS COMMAND ====================

  function handleCommand(command) {
    if (!topic?.ros?.isConnected) {
      setError("ROS 2 is not connected.");
      return;
    }

    if (["stop","arm_stop","pump_off"].includes(command)) {
      clearInterval(timer.current);
      timer.current = null;
      setArmCommand("stop");
      setCurrentCommand("stop");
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
        {connected ? "Mega online · Hold to move, release to stop" : "Waiting for Mega USB"}
        <br />{connected && feedback}
      </p>

      {/* ==================== WHEEL CONTROL ==================== */}

      <div className="wheel-control">

        <h3>Robot Movement</h3>

        <div className="control-grid">

          {/* Forward */}

          <button
            type="button"
            className="control-button top"
            {...hold("forward")}
            disabled={!connected}
            title="Forward"
          >
            ↑
          </button>

          {/* Turn Left */}

          <button
            type="button"
            className="control-button turn-left"
            {...hold("left")}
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
            {...hold("right")}
            disabled={!connected}
            title="Turn Right"
          >
            ↷
          </button>

          {/* Strafe Left */}

          <button
            type="button"
            className="control-button middle-left"
            {...hold("strafe_left")}
            disabled={!connected}
            title="Strafe Left"
          >
            ←
          </button>

          {/* Backward */}

          <button
            type="button"
            className="control-button bottom"
            {...hold("backward")}
            disabled={!connected}
            title="Backward"
          >
            ↓
          </button>

          {/* Strafe Right */}

          <button
            type="button"
            className="control-button middle-right"
            {...hold("strafe_right")}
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
            {...hold("arm_up")}
            disabled={!connected}
            title="Arm Up"
          >
            ↑
          </button>

          {/* Arm Down */}

          <button
            type="button"
            className="control-button arm-down"
            {...hold("arm_down")}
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
            disabled={!connected || !board?.pump}
          >
            {board?.pump ? "Pulse 0.5 s" : "Disabled in firmware"}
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
