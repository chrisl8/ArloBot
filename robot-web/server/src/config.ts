import { homedir, tmpdir, userInfo } from 'node:os';
import { join, resolve, sep } from 'node:path';

export interface Config {
  host: string;
  port: number;
  /** Holds the STOP file. */
  stateFolder: string;
}

export function readConfig(env: NodeJS.ProcessEnv): Config {
  const port = Number(env.ROBOT_WEB_PORT ?? 8081);
  if (!Number.isInteger(port) || port < 0 || port > 65535) {
    throw new Error(`ROBOT_WEB_PORT is not a port: ${env.ROBOT_WEB_PORT}`);
  }
  const stateFolder = resolve(
    env.ROBOT_WEB_STATE_FOLDER ??
      join(tmpdir(), `robot-web-${userInfo().username}`),
  );
  // There is only a simulated robot so far, and it must never release or stop the real one.
  const realFolder = join(homedir(), '.arlobot');
  if (`${stateFolder}${sep}`.startsWith(`${realFolder}${sep}`)) {
    throw new Error(`A simulated robot must not use ${realFolder}`);
  }
  return { host: env.ROBOT_WEB_HOST ?? '127.0.0.1', port, stateFolder };
}
