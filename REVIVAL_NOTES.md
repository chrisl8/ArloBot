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

## Hardware notes

- **USB power was restored on 2026-11-29 (open decision).** On twoflower, C0 was set back to `BCD_Charger#` (pyftdi `BAT_NDETECT`) and C1 back to `PWREN#` (pyftdi `PWREN`), using `~/ftdi-fix/restore_usb_power.py` (pyftdi 0.57.2 unpacked into `~/ftdi-fix/lib`). EEPROM backups made before the write are in `~/ftdi-fix/eeprom-backup-*.bin`. The board now boots on USB alone, so bench testing works without batteries. The downsides: the robot's power switch no longer cuts the 5V line while USB is connected, and the board can feed up to about 500mA of the Pi's USB power into the Arlo power distribution board's 5V line, which can cause undervoltage on the Pi (`dmesg | grep -i voltage`). Decide once batteries are in whether to set both pins back to Tristate.
- **History: the Activity Board used to not run on USB power.** In 2015 the board's FT231X USB chip was reprogrammed so the Arlo power distribution board's switch turns everything off (blog: https://blog.ekpyroticfrood.net/ancient-history/2015/prevent-propeller-activity-board-from-running-on-usb-power/). In the FT231X EEPROM, CBUS pin **C0** was changed from `BCD_Charger#` to `Tristate` (no power from USB chargers) and **C1** from `PWREN#` to `Tristate` (no power from a computer's USB port). With only USB connected, `/dev/ttyUSB0` still appears, because the FTDI chip runs on USB power, but the Propeller is unpowered and silent: no `Propeller Activity Board Started`, no Ready packets. To test on the bench, power it through the barrel jack, or with the Arlo board switched on.
  - **To undo it:** set C0 back to `BCD_Charger#` and C1 back to `PWREN#`. Parallax's instructions use FTDI's FT_PROG on Windows. The forum thread with the full steps is saved as `PropellerCodeForArloBot/docs/Activity-Board-disable-USB-power-Parallax-forum-2015.pdf`. The original URL (https://forums.parallax.com/discussion/160774/reverse-power-flow-in-arlo-power-supply) blocks automated tools.
  - The thread also explains why: without the change, the board's 5V regulator leaks USB power out through the barrel jack into the power distribution board's 5V line (one user measured 650mA).

## To check once batteries are in

- **USB relay board:** it is physically mounted, but it's unknown whether anything is wired through it. `useUSBrelay` is `false` on twoflower, and the setup script no longer installs `pylibftdi` or the udev rule (see the table above). It may matter for the DHB-10 motor controller, which used to need an occasional power cycle to start working. If the DHB-10 hangs, check whether the relay board powers it before deciding whether to keep that code.
- **USB power on the Activity Board:** see the open decision under Hardware notes.

## CI

- `.github/workflows/setup-jazzy.yml` now also runs on pushes to `revival`, and passes `ARLOBOT_BRANCH` so the script installs the pushed branch's code instead of always cloning `jazzy`.

## Known risks not addressed yet

- Node/website dependencies are unpinned (`package-lock.json` is gitignored and the script runs `npm update`), so each install gets whatever is newest within the semver ranges. `npm run build` for the website is the most likely thing to fail.
