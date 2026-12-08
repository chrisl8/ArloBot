# robot-web

The new web interface for the robot. It will replace `node/` and `website/`, which are still what the robot runs.

**So far it only works with a simulated robot.** It has STOP and Resume, the status strip and the Diagnostics screen. Drive, Map and Tasks are placeholders.

## Run it

Needs Node 24 or newer.

```bash
npm ci
npm run dev
```

Open the address Vite prints (normally http://localhost:5173). The Diagnostics screen has switches that operate the simulated robot, including ways for it to fail.

To run the built version, use `npm run build` and `npm start`, then open http://localhost:8081.

| Setting                  | Default                     |                                                                                        |
| ------------------------ | --------------------------- | -------------------------------------------------------------------------------------- |
| `ROBOT_WEB_PORT`         | `8081`                      | `npm run dev` expects the default                                                      |
| `ROBOT_WEB_HOST`         | `127.0.0.1`                 | The address to listen on                                                               |
| `ROBOT_WEB_STATE_FOLDER` | a folder in the temp folder | Holds the `STOP` file. `~/.arlobot` is refused, because that belongs to the real robot |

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
  - `robot/`: the robot behind one interface (`RobotAdapter`), the STOP rules and the robot's state.
  - `gateway/`: talks to browsers.
  - `brain/`: will run tasks. It must not import from `gateway/`.
- `web/`: the React app.
- `e2e/`: Playwright tests, run against the real server.

## Rules to keep

- `null` in the robot's state means unknown. Never show an old value once reports stop arriving.
- STOP acts first and is saved second. A newer STOP beats a Resume in progress. An unconfirmed STOP is repeated, a Resume never is.
- The browser never queues a command while disconnected.
- The STOP button never moves and never turns into Resume.
