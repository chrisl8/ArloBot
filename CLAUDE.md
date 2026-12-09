# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

ROS2 **Jazzy** (Ubuntu 24.04, Raspberry Pi 4) software for a Parallax Arlo robot. The default/main branch is `jazzy`. The Arlo hardware is discontinued, so the repo is focused on the author's own robot. Many old ROS1-era docs, scripts and Node/website features are stale (see the "ROS2 ToDo" list in `README.md`). Don't assume a script or feature still works just because it exists.

## Hard-coded path assumptions

Code throughout the repo assumes these locations. Keep them in mind when editing or running anything:
- Repo at `~/ArloBot` (e.g. `node/personalData.js`, `startpm2.sh`, `ros_rebuild.sh`). CI symlinks the workspace there.
- ROS workspace at `~/ros2_ws`. `arlobot_ros`, `arlobot_interfaces` (and `~/rplidar_ros`, Slamtec's `ros2` branch; the apt `ros-jazzy-rplidar-ros` crashes on this A3) are **symlinked** into `~/ros2_ws/src/`, not copied.
- Per-robot config in `~/.arlobot/`, chiefly `personalDataForBehavior.json`. The defaults/template are in `scripts/dotarlobot/personalDataForBehavior.json`. Node merges personal settings over these defaults, and shell scripts read the file with `jq`. New settings must be added to the template.
- `scripts/` is added to `PATH` by the setup script. Scripts call each other by bare name (e.g. `ros_kill.sh`).

## Commands

Install/update everything (also the CI "Setup Script Test"; it is idempotent and is the normal way to update a robot): `./setup-jazzy.sh`

ROS package build (from `~/ros2_ws`, after `source /opt/ros/jazzy/setup.bash`): `colcon build --symlink-install`, or `scripts/ros_rebuild.sh`. Don't build and run ROS in the same terminal. ROS is deliberately **not** sourced in the login profile; scripts source `~/ros2_ws/install/setup.bash` themselves.

Run ROS: `scripts/ros_start.sh`. It starts the systemd user service `robot-base` (`systemd/`) and shows its log. The service runs `scripts/run_robot_base.sh`, which sources `scripts/ros_prep.sh`, which finds the USB ports and exports `personalDataForBehavior.json` values as env vars, then runs `ros2 launch arlobot_ros robot_launch.py`. The launch files read those env vars, so launching directly needs them set; the comment block at the top of `robot_launch.py` lists them. Stop with `scripts/ros_kill.sh`. It kills every command containing "ros", so keep that out of the names and arguments of things that must survive, such as the `robot-web` service. The log is `journalctl --user -u robot-base`.

Node server (`node/`):
- `npm test`: Jest, matching `**/*Spec.js` in `node/spec/`
- Single test: `npx jest spec/waitSpec.js`
- Tests need `~/.arlobot/personalDataForBehavior.json`, `~/.arlobot/rosmaps/` and `~/ArloBot` to exist. See `.github/workflows/node.js.yml` for the exact setup.
- `node/tests/` holds manual scripts, not automated tests.

Website (`website/`, Vite + React 18 + reactstrap): `npm run build` (output in `website/build`, served by the Node server), `npm run dev`.

Lint/format: ESLint (airbnb + prettier) and Prettier configs are in `node/` and `website/`; run `npx eslint .` / `npx prettier --check .` there. There are no lint npm scripts. The Python ROS code is formatted with Black.

Propeller firmware: `./Install_Propeller_Code.sh` builds the code with PropWare/PropGCC and flashes it. It is **x86_64 only** and refuses to run on the Pi. It also runs as a CI build test.

Run the whole robot service: `startRobot.sh` (pm2 app "Robot" → `node/index.js`, config in `node/pm2Config.json`). Logs: `pm2 log`.

## Architecture

Three cooperating layers, plus firmware, and a replacement web interface in progress:

1. **Propeller Activity Board firmware** (`PropellerCodeForArloBot/`, C, has `COLCON_IGNORE`). It drives the motors, reads the PING/IR sensors, and enforces safety (e.g. it won't move while `pluggedIn`). Per-robot `#define`s live in `~/.arlobot/per_robot_settings_for_propeller_c_code.h` (template in `dotfiles/`). `2ndBoardCode` is for an optional QuickStart sensor board.

2. **ROS2 packages**:
   - `arlobot_ros` (ament_python): `propeller_node.py` is the bridge between ROS and the board over serial (`PropellerSerialInterface`/`PropellerSerialGateway`/`PropellerSerialDataPacketTypes`). It turns `cmd_vel` Twist messages into motor commands and turns board data into odometry/TF, `ArloStatus`/`ArloSafety`, and ROS params. `PropellerSerialTest*.py` is a standalone curses tester for the same serial protocol without ROS (`scripts/PropellerSerialTest.sh`). The launch files start robot_state_publisher, joy/teleop_twist_joy (xbox), twist_mux, rplidar, slam_toolbox and Nav2, with params in `param/`.
   - `arlobot_interfaces` (ament_cmake): custom msgs/srvs.
   - `arlobot_ros/arlobot.urdf` is **generated** from `urdf-xacro-source/*.xacro` by the setup script. Edit the xacro, not the URDF.
   - Serial protocol changes have to be made on both sides: the C firmware and the Python packet types. `checkPropellerCodeVersionNumber.py` guards against a version mismatch.

3. **Node.js server** (`node/`, CommonJS), run under pm2 on the robot:
   - `webModel.js` is the single state object pushed to browsers over socket.io (`webserver.js`, throttled emits). `robotModel.js` holds server-only state. Always mutate `webModel` through `webModelFunctions.js` so change events fire.
   - `behave.js` is a simple polling loop that calls every behavior in `behaviors/` in order. A behavior returns `false` when it is busy, which short-circuits the rest of that loop iteration. Every behavior must be safe to call repeatedly and must contain its own logic for when to run.
   - ROS is started, stopped and driven by running the shell scripts in `scripts/` through `LaunchScript.js`, so the web UI buttons and the CLI scripts share one code path. `rosInterface.js` talks to ROS through roslib over rosbridge (`ws://localhost:9090`) to watch topics and params.

4. **Website** (`website/`): a React UI that receives `webModel` over socket.io from the Node server and also connects directly to rosbridge on port 9090 (`src/utils/RosService.jsx`).

5. **`robot-web/`**: the replacement for `node/` and `website/`, in progress. It is a separate npm workspace (TypeScript, with a committed lockfile, so use `npm ci`) with STOP, driving, starting and stopping ROS, maps with waypoints and navigation, and some status so far. Navigation has not been tested with the real robot driving (see `REVIVAL_NOTES.md`). It runs against a simulated robot by default. On the robot it connects to ROS with rclnodejs (`robot-web/ros/`, installed only there) and runs as the systemd user service `robot-web`, on port 8081 (install or update it with `scripts/install_robot_web.sh`), next to `node/` and `website/`, which still do everything else. Both servers share `~/.arlobot/status/STOP`. Run `npm run check`, `npm test` and `npm run e2e` there before committing. Read `robot-web/README.md` first, especially "Rules to keep".

`cypress-tests/` holds old E2E tests for the web UI (no npm test script). They are known to need updating.
