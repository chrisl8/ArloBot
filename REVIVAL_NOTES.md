# 2026 Revival Notes

A running log of changes made while reviving the robot on the `revival` branch.
If something breaks, check here first to see whether one of these changes caused it.

## Setup script (`setup-jazzy.sh`)

| Change | Why | If something breaks |
|---|---|---|
| Adds the `noble-updates` apt pocket if it's missing (handles both `ubuntu.sources` and `sources.list`) | A fresh Ubuntu Server 24.04 from Raspberry Pi Imager (Nov 2026) didn't have it, so ROS failed with unmet `liblz4-dev`/`libzstd-dev` dependencies. | Check `/etc/apt/sources.list.d/ubuntu.sources`. The `Suites:` line without `security` should include `noble-updates`. |
| ROS apt repo is now added with the `ros2-apt-source` .deb instead of downloading `ros.key` and writing `ros2.list` | Official method since 2025. It keeps the signing key current automatically. | apt errors mentioning `Signed-By` or `NO_PUBKEY`: check `/etc/apt/sources.list.d/` for a leftover `ros2.list` next to `ros2.sources`. |
| Installs `ros-jazzy-ros-base` instead of `ros-jazzy-desktop` | Headless Pi. Saves a lot of download and disk. | `package 'X' not found` at launch: X was coming from desktop. Add it to `arlobot_ros/package.xml` and rerun the setup script. |
| Added runtime deps to `arlobot_ros/package.xml` (joy, teleop_twist_joy, robot_state_publisher, xacro, python3-serial/six/yaml, and so on) | So `rosdep` installs what the launch files and Python code need now that desktop is gone. | Same as above. |
| ~~`rplidar_ros` from apt instead of building Slamtec's `ros2` branch~~ **Reverted.** | The apt `ros-jazzy-rplidar-ros` is a different, older port (SDK 1.12, executable `rplidar_composition`, not `rplidar_node`). It crashed with `malloc(): invalid size` right after starting a scan on our A3 (HW rev 6, FW 1.27). | Back to cloning Slamtec `ros2` into `~/rplidar_ros` and symlinking it into the workspace, as before. |
| Removed apt packages `xvfb`, `moreutils`, `imagemagick`, `fswebcam`, `zbar-tools`, `python3-pip`, `libftdi1-dev` | Unused, or only needed for optional hardware/features (Cypress, log.io, desktop screenshots, camera, QR codes, USB relay board). | The list and how to restore each one is in a comment in the script. |
| Removed `pip3 install pylibftdi` and the libftdi udev rule (`scripts/addRuleForUSBRelayBoard.sh`) | USB relay board isn't in use right now. | Only matters if `useUSBrelay` is turned on. |
| Removed global npm `log.io` / `log.io-file-input` | Only `scripts/log-watcher.sh` used them. | `log-watcher.sh` prints install instructions. |
| Cypress (`cypress-tests/`) is no longer installed on the robot | Stale tests. Big download. Should run from a dev machine anyway. | n/a |
| Removed the `resetUSB.sh` sudoers line | `${SCRIPTDIR}` was undefined, so it pointed at `/resetUSB.sh`. Nothing calls it. | n/a |
| New `ARLOBOT_BRANCH` env var (default `jazzy`) picks the branch to clone/checkout | So a branch like `revival` can be installed and tested. | Running the script without it checks out `jazzy`. |
| Latest-release lookups for ros-apt-source and nvm use the `github.com/<repo>/releases/latest` redirect instead of api.github.com. Fixed the `curl -s curl -s` typo. Fails clearly if the lookup fails and nvm isn't installed. Defined the missing `BRIGHT_MAGENTA` color. | The API's unauthenticated rate limit made the first CI run fail with a 403. | If a lookup fails, check that github.com is reachable from the machine. |
| Cron `@reboot` entry is appended to the existing crontab instead of replacing it | Bug fix | n/a |
| Removed the `chrisl8`-only `robotStatusUser` account creation | It made an empty login account "for anyone who needs to use it". Nothing in the robot uses it, and the owner no longer remembers its purpose. | n/a |
| Dropped the `chrisl8`-only diffs against `teb_local_planner` and `slam_toolbox` source checkouts | Those aren't built from source anymore. | n/a |

## Other fixes

- `node/killROS.js` called `scripts/kill_ros.sh`, which was renamed to `ros_kill.sh` in an earlier cleanup. The web UI's stop-ROS action failed with exit code 127.
- `setup-jazzy.sh` discards local changes to the generated `arlobot_ros/arlobot.urdf` before `git pull`. Its header contains the install path, so it is always "modified" on any user other than `chrisl8`.
- `scripts/ros_start.sh`, `ros_kill.sh` and `ros_rebuild.sh` weren't marked executable in git, so starting or stopping ROS from the web UI (Node) failed with `Permission denied`.
- `PropellerSerialTest.py` read `~/.arlobot/arlobot.yaml`, which no longer exists. It now reads `activityBoardbaudRate` and `driveGeometry` from `personalDataForBehavior.json`, the same keys `ros_prep.sh` uses.
- `robot_launch.py` didn't actually pass our param files. It wrapped them in `TextSubstitution(text=str(PathJoinSubstitution(...)))`, and `str()` of a substitution object isn't a path. Nav2 was also given `slam_params_file` instead of `params_file`, and `'use_sim_time '` with a trailing space. So slam_toolbox and Nav2 both ran on their built-in defaults ("Parameter file path is not a file" warning). Fixed. **If mapping or navigation behaves differently than in 2024, this is why:** our `nav2_params.yaml` and `mapper_params_online_async.yaml` are now in effect for the first time.
- Applying `nav2_params.yaml` exposed `CostCritic.consider_footprint: true` while the costmaps use `robot_radius`. That makes controller_server crash on startup. Set it to `false` (Arlo is round).
- rosbridge was commented out of `robot_launch.py`, and nothing else started it, so the web UI and Node couldn't reach ROS on port 9090. Re-enabled it (using `AnyLaunchDescriptionSource` for its XML launch file).
- `node/rosInterface.js` still used ROS 1 names, so once rosbridge was up its subscriptions failed. Changes:
  - Message and service types are now `arlobot_interfaces/msg/...` and `arlobot_interfaces/srv/UnPlug`.
  - Parameters are addressed as `/arlobot:ignoreProximity` and so on (rosapi's `<node>:<param>` form; propeller_node runs as `/arlobot`). Tested: setting one from Node makes propeller_node resend settings to the board.
  - `mapName` is no longer polled, because no ROS 2 node has that parameter. `setParam('mapName')` still updates webModel.
  - move_base topics became Nav2's: goals from `/goal_pose`, results from `/navigate_to_pose/_action/status` (`action_msgs/msg/GoalStatusArray`, status 4 = reached). Not tested yet; needs odometry.
  - A few `Service /rosapi/get_param does not exist` errors right after ROS starts are a harmless race: Node polls before rosapi is ready.
- **Removed the "plugged in" / self-unplug feature** from Node and the website: the `unPlugRobot` behavior, the Unplug toggle, `webModel.pluggedIn`/`unplugYourself`, the `/arlobot_unplug` service client, the `/arlobot_safety/safetyStatus` subscription, the QR-code `unplugYourself` option and the "Thank you for (un)plugging me" speech. The ROS 1 `arlobot_safety` node that backed it was never ported. **We now assume the robot is unplugged whenever it's being driven.** If auto-docking is built later, it gets designed fresh.
  - Side effect: `webModel.pluggedIn` defaulted to `true` and nothing set it false in ROS 2, so waypoint navigation (`goToWaypoint`, `pickRandomWaypoint`, the web UI's destination list) was always disabled and Make Map said "Robot is still plugged in!". Those now run.
  - Left alone: the `pluggedIn` field in the Propeller serial settings packet (`propeller_node` param, `ros_prep.sh`, firmware). It is always `false`; removing it would mean a protocol change on both sides.
- The web UI's Start ROS button died immediately: `node/index.js` still launched `scripts/start-robot.sh`, which was renamed to `ros_start.sh` in `877571f`. The spawn failed, and the behavior loop treated that as "ROS exited" and ran `ros_kill.sh`. Fixed.
  - pm2 doesn't get the login profile's `PATH`, so scripts that call each other by bare name failed under Node (`ros_kill.sh: command not found` from `ros_start.sh`'s cleanup). `index.js` now adds `scripts/` to `PATH` at startup.
  - ROS exits, launch errors and Start/Stop requests from the web page (with the client's address) are now always logged to `pm2 log`. Before, they only showed with debugging on, which is why this failure was silent.
- Removed the on-robot kiosk browser: `node/index.js` launched `scripts/runFirefox.sh` when `launchBrowser` was true (the default), to show the web UI on a screen attached to the robot. The Pi is headless and Firefox isn't installed, so it just exited. Deleted the script, the code and the `launchBrowser` template setting. An old `launchBrowser` key left in a personal `~/.arlobot/personalDataForBehavior.json` is ignored. (`cypress-tests/.../0-2-siteStartupLayout.cy.js` still expects `launchBrowser:` on the page; those tests are already known to be stale.)
- Removed desktop screenshots: `node/saveScreenShotForWeb.js` grabbed the robot's X desktop with imagemagick every polling cycle for the web page's Video card ("Desktop Screenshot"). The Pi is headless, so it only ever logged "This system does NOT appear to have a screen ... Suspending screenshots." The Video card was removed with camera support (below).
- **Removed camera and QR-code support.** There is no camera on the robot (an old ASUS Xtion is available if a use for it turns up). Removed `node/getQRcodes.js` (it called `scripts/getQRcodes.sh`, which was already gone) and its manual test, the QR polling and "turn on the light to find a QR code" logic in `behaviors/polling.js`, the web UI's Video card and Camera status button, the "I see you" camera speech, and the `useQRcodes`/`qrCameraName` template settings. Kept: adding the user to the `video` group in `setup-jazzy.sh` (harmless, and the Pi's `vcgencmd` uses it).
- **RPLIDAR left spinning all night after Stop ROS.** The A3 keeps spinning until it gets a stop command or loses power. `rplidar_node` only stops the motor when it exits on SIGINT. `ros_kill.sh` sent SIGTERM and then SIGKILL, and its "call `/stop_motor` first" step didn't fire, so the node died and left the motor running. Fixes:
  - `ros_kill.sh` sends the node SIGINT and waits up to 10s for it to exit before killing anything else.
  - New `scripts/stop_rplidar_motor.sh` stops the lidar without ROS by writing straight to its serial port. It sends the exact sequence Slamtec's SDK uses, which I captured by running `rplidar_node` under `strace` while calling `/stop_motor`: `A5 25` (stop scan), wait 100ms, then `A5 F0 02 00 00 57` (motor PWM 0). **The port must be opened with DTR cleared**, as the SDK does. pyserial asserts DTR on open by default, and with DTR asserted the A3 ignores the PWM command (my first version of the script failed for this reason). The script finds the port from `/dev/serial/by-id` itself, because `find_RPLIDAR.sh` needs `node` on the PATH. It does nothing while `rplidar_node` is running. `ros_kill.sh` runs it at the end as a backstop.
  - Node (`behaviors/handlePowerWithoutROS.js`) runs that script on startup and every 5 minutes when ROS is not running or starting.
  - Verified by eye on twoflower: the `/stop_motor` service stops the lidar, it stays stopped after a SIGINT exit, and `stop_rplidar_motor.sh` stops a spinning lidar from a plain shell.

- **Stationary odometry without the motor controller.** `propeller_node.py` already had a fallback: when no odometry packets arrive from the board, it broadcasts the last known position (odom→base_footprint TF and `/odom`, 10 Hz). But its `watchDog()`, which turns the fallback on, was never called. Now it runs on a 1s ROS timer. With the DHB-10 unpowered, the board sends no odometry, and about 2s after startup the node logs "No odometry from the Propeller board: broadcasting stationary odometry". Verified on twoflower with the Activity Board on USB power only: `/odom` publishes at about 10 Hz, the `odom`→`base_link` TF exists, slam_toolbox publishes a `/map` from the lidar, and Nav2 comes up ("Managed nodes are active"). The robot can't move, so this only tests startup and the map-from-standing-still path.
  - At startup the board sends "Activity Board Ready" a few times in the first second, until ROS's settings match the board's. That is the normal handshake, not a reset loop.
- **Nav2 used over 2 of the Pi's 4 cores while idle.** `nav2_bringup`'s `navigation_launch.py` (default `use_composition=False`) ran each of 10 Nav2 servers plus the lifecycle manager as its own process. Each process cost 20–25% of a core even with nothing to do, mostly DDS and executor overhead per process. The load average was around 14 and 28% of CPU time was kernel time. `robot_launch.py` now launches Nav2 itself, composed into one `component_container_isolated` (`nav2_container`, respawns if it dies), and runs only the servers we use: controller, planner, behavior (spin/backup/wait), bt_navigator, velocity_smoother and collision_monitor. Dropped: smoother_server (the default behavior trees don't use it), route_server, waypoint_follower and docking_server. Their sections in `nav2_params.yaml` are now unused. Measured on twoflower at idle, same conditions: total CPU went from about 72% to about 28%, kernel time from 28% to 7%, Nav2 from about 200% to 59% of one core, load average from about 14 to about 2.5, and memory used down by about 250 MB.
- **Nav2's velocity commands bypassed twist_mux.** collision_monitor published straight to `/cmd_vel`, the same topic twist_mux publishes to, and twist_mux's `nav_vel` input had no publisher. So the joystick couldn't override navigation. collision_monitor now publishes to `nav_vel`. A test goal was thought to verify the whole chain, but twist_mux blocked `nav_vel` until 2026-12-12; see step 5 below.
- On the bench, a Nav2 goal gets a plan (shown in RViz) and then ends ABORTED, because the robot never moves. That's expected until the motors have power.
- The idle timeout (`idleTimeoutInMinutes`, default 15) stops ROS after that many minutes without `/cmd_vel`, so on the bench ROS always stops 15 minutes after it starts. That's intended. Since step 5 of the web rebuild, robot-web does this and the old server doesn't; pause it on the Tasks screen. RViz keeps showing the last map and scan it received, so it isn't obvious that ROS has stopped.
- **Pushover crash killed ROS.** `pushMe.js` (called by the `loadMap` behavior's "Where am I?" once ROS is up) sent to Pushover even with empty `pushover` settings. `tts.js` checked only `USER`. The library throws on any API error unless its constructor has an `onerror` handler. Node's uncaught-exception handler then ran `ros_kill.sh`, so ROS shut down a few minutes after starting. Both now skip sending unless `USER` and `TOKEN` are both set, and they log API errors instead of throwing.
- **Web safety fixes (partly tested on the robot).** Found by reading the code.
  - Tested on twoflower, wheels off the ground, 2026-12-07: ROS starts stopped when the STOP file exists; drive commands sent while stopped reach `/cmd_vel` but the wheels don't move; the web joystick drives the wheels, and they stop on release (about 1 second from 0.5 m/s); `save-map.sh` writes the map files.
  - Also tested there, driving `/tab_vel` at 0.1 m/s from a script and sending the web page's own socket signals: STOP while drive commands kept coming stopped the wheels (last movement 0.84s after STOP) and they stayed stopped; Resume caused no movement; when commands were cut off mid-drive, the wheels' last movement was 1.5s after the last command. Maps saved from the web page were written to `~/.arlobot/rosmaps/`.
  - STOP during a Nav2 goal cancelled the goal (last wheel movement 0.83s after STOP). A second goal sent while stopped didn't move the wheels, and Resume cancelled it without any movement.
  - Stopping Node while the robot was stopped (which also shuts ROS down) caused no movement with drive commands still arriving, and the robot was still stopped after Node and ROS were started again.
  - **Not tested on the robot yet:** STOP while driving with the Xbox controller.
  - The web page's Emergency STOP only wrote `~/.arlobot/status/STOP`, and nothing acted on it. `propeller_node` now has an `/emergency_stop` service (`std_srvs/SetBool`) that sends a zero move and blocks movement until released. It publishes its state on `/emergency_stop_active` every second, and starts stopped if the STOP file exists. Node calls the service and cancels Nav2 goals, both on stop and before release. The button only shows Resume once the robot confirms the stop (or ROS isn't running). This does not cover the firmware's own obstacle-escape movement; the physical MOTORS switch is still the real emergency stop.
  - `propeller_node` stops the robot if it is moving and no `cmd_vel` arrives for 0.5 seconds (the firmware's own timeout is 5 seconds by default). Keyboard teleop therefore stops about 0.5 seconds after the last keypress, and may stutter when a key is first held, until the keyboard starts repeating it.
  - Removed the `arlobot_safety/safetyStatus` subscription, whose handler read a field that `ArloSafety` doesn't have.
  - A timeout after a serial write left `PropellerSerialInterface` marked busy, which blocked every later send. Fixed.
  - The web joystick published to a topic that twist_mux doesn't listen to. It now uses `/tab_vel`, every 200 ms.
  - Map names from the web page reached a shell `eval`. Map and waypoint names are now limited to letters, numbers, `-` and `_`, and `save-map.sh` is run without `eval`. It also uses `ros2 service call` now instead of ROS 1 `rosservice`.
  - All of `personalData`, including the Pushover tokens and cloud server password, was sent to the browser. Now only simple settings that exist in the template are sent.
  - STOP plays a sound with `aplay`, which isn't installed on the Pi. The unhandled spawn error crashed Node in a loop, and each crash ran `ros_kill.sh`. `tts.js` now logs audio errors instead.
  - The web page's "Make Map" button ran `make-map.sh`, which launches a file that no longer exists, so the Save Map box never appeared. slam_toolbox already starts with ROS, so the button is gone and the box shows whenever no saved map is loaded. `make-map.sh` and Node's `makeMap` behavior are now unused.
  - Still broken: saving and going to waypoints, and loading maps, use ROS 1 commands.
- **Nav2's costmaps were ignoring `nav2_params.yaml`** since Nav2 was composed into one process (`4deec72`). They ran on Nav2's defaults (robot radius 0.1 m instead of 0.22 m, no rolling local costmap), and no path could be planned. The costmaps are nodes created inside the planner and controller servers, and only see parameters given to the container process, so `robot_launch.py` now passes the file there too. Checked on twoflower: both costmaps report our values and Nav2 plans and drives. To check: `ros2 param get /global_costmap/global_costmap robot_radius` should say 0.22. The CPU figure measured for the composed Nav2 was taken with the wrong costmap settings, so it needs measuring again.
- **rclnodejs trial on twoflower, 2026-12-07: it passed, so the new web server should use it instead of roslib over rosbridge.** The trial scripts were thrown away. rclnodejs 2.3.2, Node 26.13.1, arm64, Jazzy; the robot was kept stopped throughout.
  - Installs with plain `npm install` in about 2 minutes, with ROS and the workspace sourced. It ships a prebuilt Jazzy arm64 binary and generates JavaScript for every sourced message package, including `arlobot_interfaces`. It must also be run with ROS sourced.
  - Read `ArloStatus`; sent a `navigate_to_pose` goal, got feedback, cancelled it and got the cancelled result.
  - One process kept running through a ROS stop and start. Topics and the action client reconnected by themselves.
  - Cost with `/arlo_status`, `/map` and `/scan` subscribed (30 second samples, similar message counts): rclnodejs 7% of a core and 103 MB. roslib client 2% and 73 MB, plus rosbridge at 56% and 102 MB (8% before subscribing).
  - For the new server: after ROS stops, the last values stay in memory and the action server is still reported as available for several seconds (10 to 15 in this run). Treat data as unknown once messages stop arriving, above all the STOP state. Nav2 feedback arrives at about 100 messages a second, so throttle it before sending it to browsers.
  - `npm audit` reports a high severity fault in its `tar` dependency. npm also warns that its install scripts aren't in `allowScripts`; they ran anyway, but may need approving in a later npm.
- **Web interface rebuild, step 1 (`robot-web/`).** A new TypeScript server and React app, with STOP, a status strip and Diagnostics, working only against a simulated robot. Nothing on the robot uses it, and `node/` and `website/` are unchanged. `robot-web/README.md` says how to run it. Next: the rclnodejs connection and the Drive screen. Then ROS as a systemd service, the Map, Tasks and Diagnostics screens, and removing the old server and site.
- **Web interface rebuild, step 2: the real robot and the Drive screen.** The new server connects to ROS with rclnodejs and runs on twoflower beside the old one, started by hand with `start_robot_web.sh` (port 8081). Checked on twoflower on 2026-12-07 with STOP on: live values match `ros2 topic echo`; STOP is confirmed in about 0.1 s; with `propeller_node` frozen, the values become unknown and STOP reports a failure after 2 s; the server keeps running through `ros_kill.sh` and reconnects when ROS starts. It used about 9% of a core and 144 MB. Driving tests the same evening, wheels off the ground, proximity sensors ignored, from an emulated phone browser on another computer (not yet from a real phone):
  - All four directions at all three speeds reach the chosen speed. The wheels take about 1 s to stop after letting go.
  - STOP with a second finger: confirmed in 0.1 s, wheels still after 1.1 s. Resume with the thumb still down doesn't move the robot.
  - Wheels still after 1.1 s when the page is closed, 1.3 to 1.4 s when the connection freezes, and 1.6 s after the last command when the server is killed. The last is the slowest because nothing sends a zero, so it waits for `propeller_node`'s limit (`VELOCITY_COMMAND_TIMEOUT`). It was 1.9 s before that limit was lowered from 1 s to 0.5 s; driving in all directions at all speeds still works with the lower limit.
  - After a 3 s freeze with the thumb still down, the robot set off again. Now the joystick has to be let go after more than 1 s without driving.
  - STOP and Resume work across the old and new sites in both directions. On Resume from the new site, STOP can flicker on again for a moment, because the old server repeats its STOP until it notices that the file has gone. The old server also releases the robot a little later, so it now checks the STOP file first. STOP pressed 0 to 2 s after Resume on the new site stayed on in 14 out of 14 tries.
  - Not explained: one "Unable to cancel navigation" timeout in the new server's log, before these tests. It didn't happen again.
- **Web interface rebuild, step 3: services, and starting and stopping ROS from the new page.** ROS is now the systemd user service `robot-base` and the new server is `robot-web`, which starts on boot. `robot-web/README.md` explains them. Checked on twoflower on 2026-12-07 with STOP on:
  - Starting and stopping ROS from the new page, the old site and a terminal, in all nine combinations: both sites showed the right state, no ROS processes were left and the new server kept running. ROS takes 15 to 19 s to start and 6 to 13 s to stop.
  - A failed start and a crashed `ros2 launch` show as failed, with the end of the log. Nothing is left running.
  - With `propeller_node` killed, it takes about 20 s until the page says that ROS is not responding, because ROS keeps listing it. The STOP state becomes unknown after 4 s.
  - With the new server killed, it was back and showing ROS after 14 s. ROS kept running and STOP stayed on.
  - The old server's idle timeout also stopped ROS that was started through the new server, after 15 minutes. (Moved to robot-web in step 5.)
  - `propeller_node` now stops the wheels when it exits. Before, only the board's own 5 s limit did.
  - After a reboot the new server came up by itself before anybody logged in, with STOP still on, and connected to ROS when it was started from there. The Wi-Fi was up 4 s before the server started, so the opposite order is not tested.
  - With the wheels off the ground and turning at the slow speed (2026-12-08), they stopped promptly when ROS was stopped as the page does it, with `ros_kill.sh`, and by killing `ros2 launch` with SIGKILL. One run each, judged by eye, because nothing reports the speed once `propeller_node` has gone.
  - Found on the way: a signal that interrupted a send left the serial port marked as busy, so the stop on exit waited for more than a second. Fixed in `PropellerSerialInterface.py`.
- **The Propeller board sometimes never finished starting.** It repeated "Propeller Activity Board Ready" and sent no status. Until it is initialized, the board reads one packet every 500 ms into a 64 byte buffer. `propeller_node` answers each "Ready" with two packets, and `watchDog()`, which has run every second since `b41e144`, sent the settings as well. A simulation of the buffer got stuck in the same way, and not without the extra packet. `watchDog()` now sends settings only after 1.5 s without a "Ready". On twoflower with STOP on, one of the two starts whose logs I compared before the fix was stuck for its whole 50 s; after it, 10 out of 10 worked, about 1 to 1.5 s after the first "Ready". No firmware change.
- **Web interface rebuild, step 4: the Map screen.** Maps, waypoints and going to a place, with the simulated robot and the real one. `robot-web/README.md` explains how it works.
  - `robot_launch.py` now starts `map_and_localization_slam_toolbox_node`, which can switch between making a map and only using one. Its authors call it experimental. On twoflower, standing still, it used about 7% of a core making a map, 8 to 9% using one, and 70 to 104 MB.
  - Checked on twoflower on 2026-12-08, standing still with STOP on: the lidar points lie on the walls of the map; save, load, continue mapping and new map take 0.2 to 2.4 s; a position that was 15 cm and 10° wrong was corrected to within 2 mm and 0.1°; after a restart of the web server it still knows which map is loaded; after a restart of ROS the saved map loads again.
  - The web server uses about 18% of a core with the Map screen closed and 21% with it open, and it sends about 7 and 21 kB/s. It was 29% and 32% until `/tf` was read from its raw bytes.
  - Goals were tried with the real rclnodejs and a stand-in for Nav2, in another ROS domain: arriving, failing, being refused, cancelling, and being accepted too late.
  - **Not tested: the robot driving to a goal, and making a map while driving.** See the next section.
- **The 4 upper PING sensors aren't connected, and they blocked the robot.** They read a constant 0.217 m at 0, 28, 180 and 332 degrees. Fixed on 2026-12-10: `NUMBER_OF_PING_SENSORS` is 10 instead of 14 in twoflower's firmware header, which drops numbers 10 to 13. The QuickStart board didn't need to change. The board now says safe to proceed and to recede, with speed limits 78/220 instead of 20/20.
  - The 10-sensor build exposed memory bugs that were already in the firmware, and that only showed with some memory layouts. The gyro cog's stack was 128 bytes (`uint8_t`), smaller than a cog's own bookkeeping. The lines from the QuickStart board weren't ended with a 0 before `strtok`. The safety cog's stack was also small. Also fixed: `serialBusy` is now `volatile`, and the send timeout could never fire (a `uint8_t` counter compared with 1000). Even the unchanged 14-sensor build sometimes ran part of its startup twice, and the 10-sensor build flooded the line with memory contents or hung.
  - Flashed from the Pi with Parallax's PropLoader, built for the Pi in `~/proploader` there; `Install_Propeller_Code.sh` refuses to run on the Pi. `proploader` leaves the port without `hupcl`, so the board isn't reset when ROS opens the port until `stty -F /dev/ttyUSB0 hupcl` is run. Fixed builds for 10 and 14 sensors are in `~/.arlobot/firmware`, and both headers in `~/.arlobot`.
  - The board must start with MOTORS on. Its odometry cog first waits for an answer from the motor controller, and if MOTORS is off at start it waits forever: no odometry or sensors reach ROS until it is reset with MOTORS on. That was so before as well.
  - Still open: the gyro heading drifts about 0.2 rad/s while standing still (only shown in `arlo_status`, not used for driving; `gyroZvel` is a `uint8_t`, so negative rates wrap), and about one start in four reports "Gyro Error: Bytes should be 9, but was 6".
  - **The board's own escapes now really move the robot.** With the 14-sensor build, a missing upper sensor always counted as an obstacle behind the robot, so the board was never safe to back up: an escape ended as "trapped" and the wheels stayed still. Now it backs away from anything under a halt distance, and STOP (a zero move) can't stop that; only MOTORS can. Halt distances are 12 cm for front center, 10 cm for the near sensors and 5 cm for the far ones, so a hand only starts an escape when it is that close.
  - Reviewed after the flash, and nothing found that breaks the serial link or the copying of readings. Left as they were, none of them seen happening:
    - The send timeout uses `sleep(0.0001)`, which is `sleep(0)` because `sleep` takes whole seconds, so it gives up after about 10 ms instead of 0.1 s. When it does, it drops that packet and prints an error that can land in the middle of another cog's packet. It never fired in the logs.
    - `receiveData` writes one byte past `pcData` before it notices a packet is too long. The main loop's `switch` has no `default`. The `serialBusy` lock isn't atomic, and `dprint` doesn't use it. A cut-off line from the QuickStart board such as `p.` sets PING 1 to 0.
  - Each sensor gets a new reading only about every 1.2 s. The readings that change all do so within 0.2 to 0.4 s, then nothing changes for about 0.8 s. The QuickStart board's firmware is the original 14-sensor build, so it probably spends that time waiting for echoes from the 4 unconnected sensors. That was so before as well. A QuickStart build with 10 sensors should fix it, but the board has no USB connection now, so it is left as it is.
- **Sensors page (2026-12-10).** `propeller_node` publishes every reading from the board as `arlo_sensors` (new `ArloSensors.msg`), and `/buttons` now reports the right button number instead of always 1. robot-web shows them on the Sensors tab of Diagnostics; see its README. `propeller_node` used 9 to 18% of a core with the topic, whether the page was open or not.
  - `ToggleLED` now sends the LED packet, but it changes nothing on twoflower: the firmware's main loop sets all 5 LEDs itself (running, escaping, safe forward, PINGs slowing the robot, safe back), so a request lasts one pass of the loop. The page only shows them.
  - First readings, 30 s standing still with STOP on and nothing moving nearby. Not yet checked with a hand in front of each sensor:
    - PING 1 (front far left) jumps between 78 and 255 cm. PING 10 (rear far left) reads 255 all the time, which may be only open space.
    - IR 4 (front near right) reads 244 to 255 while the IR sensors beside it read 29 to 73. IR 8 (rear) jumps between 63 and 255, 11 times in 30 s. The other IR readings wander by a few cm.
    - All 4 floor sensors read 1 and never changed.
    - The gyro heading turned about 0.06 rad/s (3.4°/s) while the odometry heading stayed 0. See the gyro item above.
  - **A loose cable made every IR sensor read garbage, and turned off the button LEDs.** The cable to the QuickStart board carries the LED lines and a ground. With it off, all 8 IR readings jumped between 4 and 255 cm, the board escaped about every second, and the button LEDs stayed dark although the board asked for them. After it was plugged in, with the robot on blocks and the area clear, no sensor crossed a slow-down or halt distance for 45 s, and a hand in front of each sensor showed on the page. If the IR readings go wild again, check that cable first. Some readings still move with nothing near: PING 2 between 45 and 255, PING 9 between 46 and 138, IR 4 between 46 and 146.
- **Web interface rebuild, step 5: Tasks and the idle timeout (2026-12-11).** robot-web runs jobs (wander, patrol, go home when idle) and the idle timeout, and the old server's idle timeout is removed. `robot-web/README.md` explains them. Checked on twoflower on blocks, with `idleTimeoutInMinutes` set to 2 for the test and back to 15 after:
  - ROS stopped 2 minutes after it was running, with STOP pressed. A drive command started the count again, and paused, ROS ran on past 2 minutes; after switching the pause off it stopped 2 minutes later. The old server didn't stop it.
  - Found on the robot: Stop ROS replies once the stop is accepted and ROS still shows as running for a moment, so the idle timeout began a new countdown. Fixed in `fe7189b`.
  - A wander started, sent its goal and showed "Going to Near". STOP ended it ("Ended, because the robot stopped") and Nav2 cancelled the goal; Resume didn't start it again. Cancel ended another.
  - **The wheels didn't turn for Nav2, which no robot-web change could fix.** Found and fixed on 2026-12-12 with a small rclpy monitor on the robot (`ros2 topic echo` over ssh had missed everything, because it started listening too late):
    - **twist_mux blocked Nav2 all the time.** Nav2's speed reached `nav_vel`, but nothing came out on `/cmd_vel`. twist_mux's own launch file loaded its default config files on top of ours, and starts `joystick_relay`, which publishes `joy_priority` True (latched) from the start. The default "joystick" lock on that topic has priority 100, so it blocked navigation (10) and keyboard (90), but not the page (`tab_vel`) or the Xbox controller (`joy_vel`), both 100. `robot_launch.py` now passes our files as twist_mux's `config_topics` and `config_locks` arguments, and our locks file has no joystick lock. The joystick still beats Nav2 by priority.
    - **bt_navigator gave up while the controller drove on.** Its `default_server_timeout` of 20 ms was too short for the controller to accept each new path on the Pi, so the goal failed after about 1 s, while the controller kept driving until it "reached the goal" 1.2 s later. The page showed the trip as failed with the wheels still turning. Now 1000 ms. robot-web now also cancels the controller's `follow_path` goals after a failed trip, and with every cancel of navigation (STOP, Cancel, the joystick).
    - After both fixes, on blocks: three Gos of 0.5 m arrived (the position follows the wheel odometry, so a short goal is reached). STOP in a 2 m trip at 0.38 m/s had the wheels still within about 1 s, and Resume left them still. A wander reached Near, waited, and set off for Home.
    - Still failing on blocks: trips that turn the robot end with "Nav2 lost the position of the robot", which is the controller's "Lookup would require extrapolation into the future" while slam_toolbox drops scans ("queue is full"). On blocks the wheels report a turn that the lidar doesn't see, so this may not happen on the floor. It did; see "Nav2 on the floor" below. Raising the local costmap's `transform_tolerance` (default 0.3 s) to 0.5 was not enough on its own.
    - The first ROS start after a reboot had no lidar: `rplidar_node` died with "Can not start scan: 80008002!" (a timeout), and every later start worked. Restart ROS if that happens. robot-web now shows "No lidar" when `rplidar_node` is missing 20 s after propeller_node appeared (or at once if it was there before), and the Map and Tasks screens give that as the reason for a missing position. Checked on twoflower by killing `rplidar_node`.

- **Nav2 on the floor (2026-12-12).** A map of the test area (`test-12-12-a`, about 8 × 8 m) was made with the joystick, and the route below was driven between four waypoints by robot-web, first at 0.2 m/s and then at 0.5.
  - **Most trips failed at first** with "Nav2 lost the position of the robot": the controller's "Lookup would require extrapolation into the future" for map→odom. slam_toolbox stamps map→odom with its last processed scan's time plus `transform_timeout`. It matches a scan after every 0.5 m or 0.5 rad, and on the Pi a match sometimes took 1.7 s; the stamp then fell behind the clock and the controller couldn't place its goal. A per-second monitor of the stamps against the clock (`/tf` and `/scan`, run on the robot) showed this.
  - **The Pi was short of CPU.** The old Node server polled `/rosapi/get_param` through rosbridge non-stop, so rosapi took about 80% of a core and rosbridge 40%. It was stopped for the test (`pm2 stop Robot`); this is a reason to hurry step 7. The MPPI controller ran at 5-7 Hz of its 20.
  - **Fixed, in `arlobot_ros/param/` (each setting has a comment):**
    - slam_toolbox: `transform_timeout` 0.2 → 2.0; `correlation_search_space_resolution` 0.01 → 0.025; `max_laser_range` 20 → 12, because it also pads the matcher's grid on every side (16 million cells at 1 cm and 20 m, which is why `test-12-12-a.posegraph` is 19 MB).
    - `correlation_search_space_dimension / correlation_search_space_resolution` must be an even whole number, which the docs don't say: 0.02 (25 cells) crashed slam_toolbox ("unable to get pointer in probability search"). Saved maps don't depend on these settings; the matcher is rebuilt on load (checked in the source and by loading `test-12-12-a`).
    - Nav2: the controller at 10 Hz, MPPI with 28 steps of 0.1 s and 1000 samples, and the local costmap's `transform_tolerance` 0.5.
  - **Results:**

    | Settings | Trips arrived | Longest slam_toolbox stall |
    |---|---|---|
    | Old server running, `transform_timeout` 0.2 | none | — |
    | Old server stopped, lighter MPPI, `transform_timeout` 0.5 | 3 of 8 | not measured |
    | `transform_timeout` 1.0 | 9 of 14 | 1.5 s |
    | `transform_timeout` 2.0 | 12 of 12 | 1.66 s |
    | Plus 2.5 cm and 12 m, at 0.2 m/s | 12 of 12 | 0.75 s |
    | The same at 0.5 m/s | 18 of 18 | 0.75 s |

  - STOP during a moving trip (at 0.2 and at 0.5 m/s) had the wheels still within 1.5 s, and Resume left them still, three times.
  - Arrival is within Nav2's `xy_goal_tolerance` of 0.25 m, so a stop 0.25 m short counts as arrived.
  - Left as they are: the collision monitor stopped the robot twice for up to 0.23 s, when odometry from the Propeller arrived more than its 0.2 s `transform_tolerance` late (odometry sometimes comes 0.15-0.22 s apart). The loop-closure search (8 m) is now the largest cost in slam_toolbox. If stalls grow with bigger maps, shrink `loop_search_space_dimension` (it must also divide evenly).
  - **Found for robot-web:** when slam_toolbox crashed while loading a map, the page still showed ROS running, with no map and no reason.
  - Follow-ups are under "Follow-ups" below.

- **The old Node server and website were removed (2026-12-12).** Starting it ate the CPU that Nav2 needed (see above), and robot-web does everything twoflower used it for. Removed:
  - `node/`, `website/`, `cypress-tests/`, `startRobot.sh`, `startpm2.sh`, `FullTestRoutine.MD` (it tested hardware and features long gone), and the `node.js.yml` and `react.js.yml` workflows.
  - pm2. `setup-jazzy.sh` now removes the `startpm2.sh` cron job and the pm2 app from robots that had them, and uninstalls pm2. Node itself stays, for robot-web.
  - rosbridge (and with it rosapi) from `robot_launch.py` and `package.xml`. robot-web uses rclnodejs; only the old server and website used port 9090.
  - `textme.sh`, `tts.sh`, `rainbowCycleLCD.sh` (with `colorList.txt`) and `log-watcher.sh`, which only ran code in `node/`.
  - `web_folder` and `webServerPort` from the settings template.
  - The `find_*.sh` scripts used `node/UsbDevice.js`. They now call `scripts/find_usb_device.sh`, which does the same in bash with `udevadm` (checked on twoflower). `listMaps.sh` lists `~/.arlobot/rosmaps/*.posegraph`. Setup adds new template settings to `personalDataForBehavior.json` with `jq` instead of `node/personalData.js`, keeping a `.bak` of the old file when it changes.
  - **Not replaced yet:** the old server stopped the lidar motor every 5 minutes while ROS was off (`handlePowerWithoutROS`). `robot_base_cleanup.sh` still stops it when ROS stops, but nothing stops it if it spins up on its own after a power-on or a USB reset. See "Follow-ups".

## To test when the robot can drive

Somebody stands near the MOTORS switch. Steps 1 and 2 passed on 2026-12-12 (see "Nav2 on the floor" above).

1. ~~Drive around with the joystick and make a map of a room. Save it.~~
2. ~~A goal 1 m away. STOP on the way, then Resume: it must stay still.~~
3. A goal further away, with Cancel on the way. Then one where the joystick is touched on the way.
4. A goal behind an obstacle, and one that can't be reached.
5. Restart ROS with the robot at Home, load the map and go to a waypoint. Then the same with the robot starting somewhere else.
6. Turn the phone's screen off during a trip: the robot arrives.
7. STOP while driving with the Xbox controller.
8. Drive from a real phone, not an emulated one, including turning its Wi-Fi off mid-drive (so far only an emulated phone browser was used).

## Hardware notes

- **USB power was restored on 2026-11-29 (open decision).** On twoflower, C0 was set back to `BCD_Charger#` (pyftdi `BAT_NDETECT`) and C1 back to `PWREN#` (pyftdi `PWREN`), using `~/ftdi-fix/restore_usb_power.py` (pyftdi 0.57.2 unpacked into `~/ftdi-fix/lib`). EEPROM backups made before the write are in `~/ftdi-fix/eeprom-backup-*.bin`. The board now boots on USB alone, so bench testing works without batteries. The downsides: the robot's power switch no longer cuts the 5V line while USB is connected, and the board can feed up to about 500mA of the Pi's USB power into the Arlo power distribution board's 5V line, which can cause undervoltage on the Pi (`dmesg | grep -i voltage`). Decide once batteries are in whether to set both pins back to Tristate.
- **History: the Activity Board used to not run on USB power.** In 2015 the board's FT231X USB chip was reprogrammed so the Arlo power distribution board's switch turns everything off (blog: https://blog.ekpyroticfrood.net/ancient-history/2015/prevent-propeller-activity-board-from-running-on-usb-power/). In the FT231X EEPROM, CBUS pin **C0** was changed from `BCD_Charger#` to `Tristate` (no power from USB chargers) and **C1** from `PWREN#` to `Tristate` (no power from a computer's USB port). With only USB connected, `/dev/ttyUSB0` still appears, because the FTDI chip runs on USB power, but the Propeller is unpowered and silent: no `Propeller Activity Board Started`, no Ready packets. To test on the bench, power it through the barrel jack, or with the Arlo board switched on.
  - **To undo it:** set C0 back to `BCD_Charger#` and C1 back to `PWREN#`. Parallax's instructions use FTDI's FT_PROG on Windows. The forum thread with the full steps is saved as `PropellerCodeForArloBot/docs/Activity-Board-disable-USB-power-Parallax-forum-2015.pdf`. The original URL (https://forums.parallax.com/discussion/160774/reverse-power-flow-in-arlo-power-supply) blocks automated tools.
  - The thread also explains why: without the change, the board's 5V regulator leaks USB power out through the barrel jack into the power distribution board's 5V line (one user measured 650mA).

## To check once batteries are in

- **USB relay board:** it is physically mounted, but it's unknown whether anything is wired through it. `useUSBrelay` is `false` on twoflower, and the setup script no longer installs `pylibftdi` or the udev rule (see the table above). It may matter for the DHB-10 motor controller, which used to need an occasional power cycle to start working. If the DHB-10 hangs, check whether the relay board powers it before deciding whether to keep that code.
- **USB power on the Activity Board:** see the open decision under Hardware notes.

## CI

- The `node.js.yml` and `react.js.yml` workflows were removed with `node/` and `website/`.

- `.github/workflows/setup-jazzy.yml` now also runs on pushes to `revival`, and passes `ARLOBOT_BRANCH` so the script installs the pushed branch's code instead of always cloning `jazzy`.
- `.github/workflows/robot-web.yml` checks and tests `robot-web/` on pushes to `jazzy` and `revival` and on pull requests, when it changes.

## Known risks not addressed yet

## Follow-ups

Findings to come back to. Nothing has been reported upstream.

### slam_toolbox: what its docs don't say

Found in the source (jazzy branch, `lib/karto_sdk/src/Mapper.cpp`; the robot runs 2.8.5) while tuning on the floor. Worth a docs PR upstream some day.

- **`correlation_search_space_dimension / correlation_search_space_resolution` must be an even whole number**, and so must `loop_search_space_dimension / loop_search_space_resolution`. The coarse search steps 2 cells at a time, so an odd count walks off the grid. The check is an assert, which release builds leave out, so the only sign is "Mapper FATAL ERROR - unable to get pointer in probability search!" and a crash.
- **`max_laser_range` sizes the matcher's grid**, not only which points are used. The grid is the search area plus `max_laser_range` on every side: at 1 cm and 20 m that is 4051 × 4051 cells, about 16 million. It is saved in the `.posegraph`, which is why `test-12-12-a.posegraph` was 19 MB.
- **`transform_timeout` is not a timeout.** map→odom is stamped with the time of the last processed scan plus `transform_timeout`. When processing a scan takes longer than that, the stamp falls behind the clock, and Nav2 fails with "Lookup would require extrapolation into the future". It has to be longer than the longest stall.
- **Saved maps don't depend on the search settings.** Loading a map rebuilds both matchers from the current parameters, so they can be changed without making a new map.
- The other settings in `mapper_params_online_async.yaml` are upstream's defaults, which were chosen for a desktop. Only the three above were changed for the Pi.

### Loop closure: more headroom

- On each processed scan (every 0.5 m or 0.5 rad), slam_toolbox matches the scan to the previous ones and to every nearby chain, and then searches for a loop closure. The loop search (8 m at 0.05 m: 81 × 81 cells × 21 angles × about 1550 points, about 200 million lookups) is now the largest cost.
- The longest stall on the floor was 0.75 s, and `transform_timeout` is 2.0, so there is room today, but a bigger map has more chains to match.
- To try: `loop_search_space_dimension` 8.0 → 4.0 (the test area is 8 × 8 m), and/or `loop_search_space_resolution` 0.05 → 0.1 (8.0 / 0.1 = 80, even). Measure the stalls (the per-second map→odom age vs the clock) before and after, and check that loops still close when driving back to Home.
- Also worth timing: `minimum_travel_distance` / `minimum_travel_heading` (more scans skipped means fewer matches), and whether the A3's 1800 points per scan could be thinned.

### The collision monitor: revisit

- It stopped the robot twice on the floor, for up to 0.23 s: "Robot to stop due to invalid source" when odometry was more than its `transform_tolerance` of 0.2 s late. It fails safe, but it makes the drive jerky.
- Odometry comes from the Propeller's main loop, which has no fixed period, and sometimes arrives 0.15-0.22 s apart (about 8 Hz).
- Decide whether the earlier choices were right: the 0.2 s tolerance against that odometry; one `FootprintApproach` polygon with `time_before_collision` 1.2 s and `min_points` 6, fed by the lidar only; and whether the PING and IR sensors should feed it (see the README's ROS2 ToDo). Making the firmware send odometry at a steady rate may be the better fix.

### Still to build or decide (from the web rebuild)

- **STOP doesn't stop the board's own escapes.** STOP sends a zero move, and the firmware's escape logic overrides drive commands, so only MOTORS stops an escape. Making STOP block escapes needs a firmware change and a flash; offered on 2026-12-10, not decided.
- **Step 6, a Settings screen in robot-web** for the per-robot options in `personalDataForBehavior.json` (starting with the sensor ignore settings such as `ignoreIRSensors`). Planned, not started.
- **HTTPS through Tailscale.** The plan was to reach robot-web only over Tailscale (no login code), with Tailscale's HTTPS so the page can be installed on the phone and keep the screen awake while driving. Not set up; robot-web is plain HTTP on port 8081.

### Cleanup on twoflower, next time it's on

(It was off for charging on 2026-12-22, so this couldn't be done then.)

- Delete every saved map and its waypoints in `~/.arlobot/rosmaps/` and `~/.arlobot/waypoints/`, including `test-12-12-a`. They were all tests and will be made again. Make a new map before the floor tests.
- Drop the two git stashes in `~/ArloBot`. They hold copies of files that are already committed.
- Delete `~/.arlobot/personalDataForBehavior.json.bak-before-ignore-ir`. The original settings were already put back.

### Other things noticed

- **robot-web doesn't notice when slam_toolbox dies.** When it crashed while loading a map, the page showed ROS running with no map and no reason. It should say that slam_toolbox is missing, as it does for the lidar.
- **The lidar motor while ROS is off.** The old server stopped it every 5 minutes; robot-web doesn't yet. Add that to robot-web (it can run `stop_rplidar_motor.sh`, which leaves the lidar alone while `rplidar_node` runs), or decide it isn't needed.
- **Nav2's container exits with a segfault on Stop ROS** (exit codes −2 and −11 in the log). It is harmless so far, as everything has already stopped, but it hides real crashes in the log.
