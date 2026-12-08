# robot-web

The new web interface for the robot. It will replace `node/` and `website/`. Until then the robot runs both.

It works with a simulated robot and the real one. It has STOP and Resume, starting and stopping ROS, the status strip, and the Drive and Diagnostics screens. Map and Tasks are placeholders.

## Run it

Needs Node 24 or newer.

```bash
npm ci
npm run dev
```

Open the address Vite prints (normally http://localhost:5173). The Diagnostics screen has switches that operate the simulated robot, including ways for it to fail.

To run the built version, use `npm run build` and `npm start`, then open http://localhost:8081.

| Setting                  | Default                     |                                                                                                                                                 |
| ------------------------ | --------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------- |
| `ROBOT_WEB_ROBOT`        | `simulated`                 | `ros` for the real robot                                                                                                                        |
| `ROBOT_WEB_PORT`         | `8081`                      | `npm run dev` expects the default                                                                                                               |
| `ROBOT_WEB_HOST`         | `127.0.0.1`                 | The address to listen on                                                                                                                        |
| `ROBOT_WEB_STATE_FOLDER` | a folder in the temp folder | Holds the simulated robot's `STOP` file. `~/.arlobot` is refused, because that belongs to the real robot, which always uses `~/.arlobot/status` |

## On the robot

`setup-jazzy.sh` installs it. To update only this, run `git pull` and then `install_robot_web.sh`, which takes some minutes and doesn't need sudo. Then open port 8081 on the robot. There is no login, so anybody on the network can drive the robot, as with the old site.

It runs beside the old web server, and both share STOP. There are two systemd user services, in `systemd/` at the top of the repository:

| Service      | What it is      | On boot | If it fails        |
| ------------ | --------------- | ------- | ------------------ |
| `robot-web`  | This web server | Starts  | Starts again       |
| `robot-base` | All of ROS      | No      | The page shows why |

This page, the old site, `ros_start.sh` and `ros_kill.sh` all control the same `robot-base`, so it doesn't matter which of them started it. The old server stops ROS after 15 minutes without driving.

```bash
systemctl --user status robot-web       # or start, stop, restart
journalctl --user -u robot-web -f       # its log
journalctl --user -u robot-base -f      # the log of ROS
```

`rclnodejs` is in `ros/`, outside the npm workspaces, because it can only be installed where ROS is. `npm audit` reports its `tar` dependency. It is used only by node-gyp, to unpack the Node headers from nodejs.org if there is no prebuilt binary. The fixed version, `tar` 8, breaks node-gyp 12.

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
  - `robot/`: the robot behind one interface (`RobotAdapter`), the STOP rules, the robot's state, and the service that runs ROS (`RosService`, `RosControl`).
  - `gateway/`: talks to browsers.
  - `brain/`: will run tasks. It must not import from `gateway/`.
- `ros/`: `rclnodejs`, installed only on the robot.
- `web/`: the React app.
- `e2e/`: Playwright tests, run against the real server.

## Rules to keep

- `null` in the robot's state means unknown. Never show an old value once reports stop arriving.
- STOP acts first and is saved second. A newer STOP beats a Resume in progress. An unconfirmed STOP is repeated, a Resume never is.
- The old server shares the `STOP` file. If it appears, stop. If somebody else removes it, stop asking for a stop, but don't release the robot.
- The robot never moves because of an old command. Drive commands return the time of the newest state, and the server refuses them if that is too old. After more than a second without driving, a joystick that is still held has to be let go first.
- After a STOP, a lost connection or anything else that ends driving, the joystick must be touched again.
- Send one zero when driving ends and then nothing, or Nav2 can't drive.
- The browser never queues a command while disconnected.
- STOP and driving depend on what the robot reports (`rosConnected`), never on the state of the service (`ros`).
- Stopping ROS presses STOP first, and goes ahead even if the robot doesn't answer.
- Nothing may cover the STOP button, so ask questions in the page and not in a dialog.
- Keep "ros" out of service names and of the arguments of anything that the server runs. `ros_kill.sh` kills every command with that in it.
- The STOP button never moves and never turns into Resume. It acts on touch, because a second finger doesn't make a click.
