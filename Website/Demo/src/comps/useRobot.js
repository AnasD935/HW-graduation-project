import { useEffect, useState } from "react";
import * as ROSLIB from "roslib";

const ROS_URL = import.meta.env.VITE_ROS_URL || "ws://127.0.0.1:9090";

export default function useRobot() {
  const [link, setLink] = useState({
    status: window.__simulationOnly ? "Disconnected" : "Connecting",
    topic: null,
  });

  useEffect(() => {
    if (window.__simulationOnly) return;
    let active = true;
    let retryTimer;
    let ros;

    function connect() {
      setLink({
        status: "Connecting",
        topic: null,
      });

      const client = new ROSLIB.Ros();

      ros = client;

      function disconnect() {
        if (!active || ros !== client) return;

        ros = null;

        setLink({
          status: "Disconnected",
          topic: null,
        });

        retryTimer = setTimeout(connect, 3000);

        client.close();

        console.log("ROS disconnected. Retrying...");
      }

      client.on("connection", () => {
        if (!active || ros !== client) return;

        console.log("ViraBot connected to ROS 2!");

        const topic = new ROSLIB.Topic({
          ros: client,
          name: "/virabot/pi_cmd",
          messageType: "std_msgs/msg/String",
          reconnect_on_close: false,
        });

        setLink({
          status: "Connected",
          topic,
        });
      });

      client.on("error", disconnect);

      client.on("close", disconnect);

      try {
        client.connect(ROS_URL);
      } catch (error) {
        console.error("ROS connection failed:", error);
        disconnect();
      }
    }

    connect();

    return () => {
      active = false;
      clearTimeout(retryTimer);
      ros?.close();
    };
  }, []);

  return link;
}