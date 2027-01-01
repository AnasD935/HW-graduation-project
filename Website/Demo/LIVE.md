# Live plant dashboard

From Website/Demo, run npm ci and npm run build. Set VIRABOT_DB to the absolute path of the existing ViraBot SQLite database, then run python dashboard.py --open with Python 3.10+. The default database path is Website/Demo/virabot.db. Open http://127.0.0.1:8765/#/plants. On a headless Pi omit --open and forward port 8765 over SSH.

The database is read-only. The identification service supplies pot_identity(aruco_id, plant_id) referencing plants(id). The dashboard reads sensor_readings and watering_logs for each pot and species every three seconds. Only completed watering with a positive volume counts. No database or credentials are included.

Robot Control requires the separate MegaPi USB bridge on /virabot/pi_cmd and /virabot/mega. Set VITE_ROS_URL at build time if rosbridge is not forwarded to localhost:9090.
