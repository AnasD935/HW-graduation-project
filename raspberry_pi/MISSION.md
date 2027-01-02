# Mission control on Raspberry Pi

The existing installer starts dashboard and watch_plants under systemd. The optional USB installation builds the ROS image with the mission adapter, starts Docker on boot and sets the bridge restart policy. Boot always starts idle. Rebuild the image on the Pi for these changes. The installer does not replace an existing busy bridge. Never run two USB owners.

Open /#/pilot on the local dashboard. ROS bridge listens on loopback 9090. For remote supervision forward both 8765 and 9090 over SSH. The control page publishes JSON String messages to /virabot/mission/request and receives /virabot/mission/state. The operator must keep the page open. A lost heartbeat, invalid sensor data or emergency stop latches a fault. Inspect the machine and restore the raised reference before restarting the bridge. A software stop is no substitute for independent physical power isolation.

## Commissioning required
Hardware motion remains uncommissioned. The supplied firmware disables automatic arm and pump. Verify normally closed limit switches, a physical stop, wheel directions, short pulse displacement, all four ranges, pump timing, probe, camera and battery with the machine supervised. Confirm that measured sonar clearance permits the final docking distance. Never weaken the clearance check to force docking.

Keep the existing approved calibration and its dashboard copy identical. The additional read-only /etc/virabot-approval/mission.json must be readable by the bridge and camera services. Its fields are commissioned (boolean), calibration (full approved object), home (integer 4?49, reserved, default camera ID 4), homeRange (mm), dropSteps (three measured downward step counts from the raised travel reference to pre-insertion, indexed by IDs 1,2,3). No live approval is shipped. Restart camera and bridge after commissioning. The arm position is relative, with manual initial reference, not automatic homing.

All tags must be visible individually from the raised travel position. Verify visibility through lowering and retreat, equal black square sizes, frontal placement, and the same camera-to-tag stand-off for each pot. Register all pots and one profile per plant before starting. Service order is 2,1,3,home. The controller uses incremental visual guidance and bounded side steps, not global localization. Home means reaching the home marker at the configured stand-off. Failures require inspection. Real braking, path clearance, gripper alignment and water output have not been validated.

## Tests
Run python -m unittest from ros. The dashboard's isolated mission scenarios use synthetic marker measurements, four ranges, an in-memory SQLite fixture and the Mega emulator. Webots now runs the shared Mission and Cycle with a mapped transit helper and projected marker feedback. See kit/Guide-AR.md. Neither test certifies hardware.
