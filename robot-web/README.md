# robot-web

The web interface for the robot. It replaced the old Node server (`node/`) and website (`website/`), which were removed in December 2026. Stopping the lidar motor while ROS is off is the one job of theirs not done yet (see `REVIVAL_NOTES.md`).

It works with a simulated robot and the real one. It has STOP and Resume, starting and stopping ROS (on the Diagnostics screen), the status strip, and the Drive, Map, Tasks and Diagnostics screens, with a Sensors tab on Diagnostics.

**The real robot has not driven to a place on the map yet.** The tests for that are listed in `REVIVAL_NOTES.md` at the top of the repository.

## Run it

Needs Node 24 or newer.

```bash
npm ci
npm run dev
```

Open the address Vite prints (normally http://localhost:5173). The Diagnostics screen has switches that operate the simulated robot, including ways for it to fail.

To run the built version, use `npm run build` and `npm start`, then open http://localhost:8081.

| Setting                  | Default                     |                                                                                                                                                                     |
| ------------------------ | --------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `ROBOT_WEB_ROBOT`        | `simulated`                 | `ros` for the real robot                                                                                                                                            |
| `ROBOT_WEB_PORT`         | `8081`                      | `npm run dev` expects the default                                                                                                                                   |
| `ROBOT_WEB_HOST`         | `127.0.0.1`                 | The address to listen on                                                                                                                                            |
| `ROBOT_WEB_STATE_FOLDER` | a folder in the temp folder | Holds the simulated robot's `STOP` file, maps and waypoints. `~/.arlobot` is refused, because that belongs to the real robot, which always uses `~/.arlobot/status` |

## On the robot

`setup-jazzy.sh` installs it. To update only this, run `git pull` and then `install_robot_web.sh`, which takes some minutes and doesn't need sudo. Then open port 8081 on the robot. There is no login, so anybody on the network can drive the robot.

It runs beside the old web server, and both share STOP. There are two systemd user services, in `systemd/` at the top of the repository:

| Service      | What it is      | On boot | If it fails        |
| ------------ | --------------- | ------- | ------------------ |
| `robot-web`  | This web server | Starts  | Starts again       |
| `robot-base` | All of ROS      | No      | The page shows why |

This page, `ros_start.sh` and `ros_kill.sh` all control the same `robot-base`, so it doesn't matter which of them started it. This server stops ROS after some minutes without driving, whoever started it (see [Tasks](#tasks)).

```bash
systemctl --user status robot-web       # or start, stop, restart
journalctl --user -u robot-web -f       # its log
journalctl --user -u robot-base -f      # the log of ROS
```

**Shut down**, on Diagnostics, presses STOP and turns the Pi off, so that the power can be cut without harming the memory card. Systemd stops `robot-base` on the way, as it does any other service. The server runs `sudo -n /usr/bin/systemctl poweroff`, which needs the sudo rule that `setup-jazzy.sh` writes to `/etc/sudoers.d/arlobot_sudoers`. Without that rule the page says "a password is required". The simulated robot only pretends to shut down.

`rclnodejs` makes its JavaScript for ROS messages when it is installed. After a new message type is added to `arlobot_interfaces` and built with colcon, run `install_robot_web.sh` again, or the server can't read it.

`rclnodejs` is in `ros/`, outside the npm workspaces, because it can only be installed where ROS is. `npm audit` reports its `tar` dependency. It is used only by node-gyp, to unpack the Node headers from nodejs.org if there is no prebuilt binary. The fixed version, `tar` 8, breaks node-gyp 12.

## Maps

slam_toolbox starts with a new map whenever ROS starts. Drive around, then save the map on the Map screen.

- **Load** only uses a map and doesn't change it. The robot is assumed to be at Home, which is where the map was begun. If the lidar points don't line up with the walls, press "Wrong place?" and show where it is.
- **Continue mapping** adds to the loaded map. Save it again to keep that.
- **Waypoints** belong to a saved map, so save a new map before adding any.
- An unsaved map is lost when ROS stops, also when the idle timeout stops it.
- A trip goes on if the browser disconnects. STOP, Cancel, the joystick and a normal stop of this server end it. After a crash of the server it goes on, and can be cancelled when the server is back.

Maps are in `~/.arlobot/rosmaps/` and waypoints in `~/.arlobot/waypoints/<map>.json`.

## Tasks

A **job** sends the robot from waypoint to waypoint of the loaded map by itself. Only one runs at a time, and the server runs it, so it goes on without a browser.

- **Wander** goes to a random waypoint, waits, and does that again until it is ended. It never picks the place it just left, or one within 0.3 m of the robot. It needs 2 waypoints, and Home counts as one.
- **Patrol** visits the waypoints chosen on the Tasks screen in that order, waiting at each, once or over and over. A waypoint deleted meanwhile is skipped. The browser remembers the list for each map.
- **Go home when idle** is a switch. When nobody has driven and no trip or job has gone on for the set minutes, the robot goes to Home once. It does nothing if the robot is within 0.3 m of Home already. It is off whenever the server starts, and it switches itself off if a trip home fails.

A job ends for good, with the reason on the Tasks screen, on STOP, anything else that means the robot may not move (such as ROS stopping), driving, Go or Cancel on the Map screen, Cancel on the Tasks screen, a change of map, or a trip that fails. Resume doesn't continue it. While a job runs, the Map screen shows its step.

The **idle timeout** stops ROS, as Stop ROS does, after `idleTimeoutInMinutes` (in `~/.arlobot/personalDataForBehavior.json`, 15 in the template) without a speed command. Every speed command counts, from this page, the Xbox controller or Nav2. It doesn't count while ROS isn't running or while a job or trip goes on. `0` switches it off. It can be paused on the Tasks screen, and switches itself on again 2 hours after the last command from any browser. The setting is read when the server starts, so restart `robot-web` after changing it. For tests, `ROBOT_WEB_IDLE_MINUTES` overrides it, and takes fractions of a minute.

## Sensors

The Sensors tab of Diagnostics shows every reading the Propeller board sends, about 10 times a second, from the `arlo_sensors` topic. It is read only while the tab is open.

- What the board decides from them: safe to go forward and back, the speed limits, cliff and floor obstacle.
- A top view with a ray per PING and IR sensor, and a table per kind with the lowest and highest reading of the last 30 s. A reading is marked when it looks wrong: stuck while the others change, jumping, or 0 or 255. These are only hints.
- The gyro heading beside the odometry heading, and its drift while odometry says the robot stands still.
- The buttons, which light up when pressed, and the LEDs.

The board doesn't tell ROS where its sensors are, so their names, directions and distances are in `server/src/robot/sensorLayout.ts`. They must match `~/.arlobot/per_robot_settings_for_propeller_c_code.h`. If the board sends a different number of readings, the page shows them by number and says so.

twoflower's board sets all 5 LEDs itself in its main loop, so they can't be switched. The LED command is there for a robot that has a free one: mark it `setByBoard: false` in the layout.

## Check it

```bash
npm run check                    # types, ESLint and Prettier
npm test                         # unit tests
npx playwright install chromium  # once
npm run e2e                      # browser tests, at phone and desktop size
```

## Layout

- `shared/`: Zod schemas for everything sent between the server and the browser, and the types made from them.
- `server/`: runs as TypeScript directly in Node, with no build step.
  - `robot/`: the robot behind one interface (`RobotAdapter`), the STOP rules, the robot's state, the service that runs ROS (`RosService`, `RosControl`), going to places (`Navigation`), and maps and waypoints (`MapControl`, `WaypointControl`, `MapFiles`). `RosRobot` is the real robot and `SimulatedRobot` the other.
  - `gateway/`: talks to browsers.
  - `brain/`: jobs (`Jobs`) and the idle timeout (`IdleTimeout`). It must not import from `gateway/`.
- `ros/`: `rclnodejs`, installed only on the robot.
- `web/`: the React app.
- `e2e/`: Playwright tests, run against the real server.

## Rules to keep

- `null` in the robot's state means unknown. Never show an old value once reports stop arriving.
- STOP acts first and is saved second. A newer STOP beats a Resume in progress. An unconfirmed STOP is repeated, a Resume never is.
- Others may create or remove the `STOP` file: a person, a script, or another program. If it appears, stop. If somebody else removes it, stop asking for a stop, but don't release the robot.
- The robot never moves because of an old command. Drive commands return the time of the newest state, and the server refuses them if that is too old. After more than a second without driving, a joystick that is still held has to be let go first.
- After a STOP, a lost connection or anything else that ends driving, the joystick must be touched again.
- Send one zero when driving ends and then nothing, or Nav2 can't drive.
- The browser never queues a command while disconnected.
- STOP and driving depend on what the robot reports (`rosConnected`), never on the state of the service (`ros`).
- A goal is sent once, when somebody presses Go or a job sends it, and only if the robot may move. It is never sent again, also not after Resume. If the robot may no longer move, the goal is cancelled, also one that Nav2 accepts late.
- Anything that replaces the map or the position cancels navigation first, and goals are refused until it is done.
- slam_toolbox repeats its last position if the lidar stops. Judge a position by the time inside it, not by its arrival.
- slam_toolbox answers the same whether loading worked or not, and can say that it saved a map when it didn't. Wait for a position after loading, and check the files after saving.
- slam_toolbox exits if the contents of a map are invalid. Save under a temporary name and rename when complete.
- The browser sends names of maps, never paths.
- The map, lidar and path are only received from ROS and sent to browsers while somebody looks at them.
- Stopping ROS presses STOP first, and goes ahead even if the robot doesn't answer.
- The robot drives by itself only after somebody presses Start on the Tasks screen, or switches on "Go home when idle". That switch is off whenever the server starts.
- A job ends for good when the robot may no longer move, when somebody takes over (driving, Go, Cancel), when the map changes, and when a trip fails. Resume never continues a job, and no job retries a failed trip.
- Every goal of a job goes through `Navigation`, with all its checks. Only the browser's state-age check is left out, because no browser sent it; `startJob` has that check instead.
- The idle timeout never stops ROS while a job or trip goes on. After it asks for a stop, it waits until ROS has left running before it counts again.
- Nothing may cover the STOP button, so ask questions in the page and not in a dialog.
- Keep "ros" out of service names and of the arguments of anything that the server runs. `ros_kill.sh` kills every command with that in it.
- The STOP button never moves and never turns into Resume. It acts on touch, because a second finger doesn't make a click.
