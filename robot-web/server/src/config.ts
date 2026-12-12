import { homedir, tmpdir, userInfo } from 'node:os';
import { join, resolve, sep } from 'node:path';
import { readIdleMinutes } from './settings.ts';

export interface Config {
  robot: 'simulated' | 'ros';
  host: string;
  port: number;
  /** Holds the STOP file. */
  stateFolder: string;
  mapFolder: string;
  waypointFolder: string;
  /** Stop ROS after this long without driving. 0 means never. */
  idleMinutes: number;
}

function idleMinutesFromEnv(env: NodeJS.ProcessEnv): number | undefined {
  const raw = env.ROBOT_WEB_IDLE_MINUTES;
  if (raw === undefined) {
    return undefined;
  }
  const minutes = Number(raw);
  if (raw.trim() === '' || !Number.isFinite(minutes) || minutes < 0) {
    throw new Error(`ROBOT_WEB_IDLE_MINUTES is not 0 or more: ${raw}`);
  }
  return minutes;
}

export function readConfig(env: NodeJS.ProcessEnv): Config {
  const port = Number(env.ROBOT_WEB_PORT ?? 8081);
  if (!Number.isInteger(port) || port < 0 || port > 65535) {
    throw new Error(`ROBOT_WEB_PORT is not a port: ${env.ROBOT_WEB_PORT}`);
  }
  const host = env.ROBOT_WEB_HOST ?? '127.0.0.1';
  const robot = env.ROBOT_WEB_ROBOT ?? 'simulated';
  const realFolder = join(homedir(), '.arlobot');
  const idleFromEnv = idleMinutesFromEnv(env);

  if (robot === 'ros') {
    if (env.ROBOT_WEB_STATE_FOLDER !== undefined) {
      throw new Error(
        'ROBOT_WEB_STATE_FOLDER is only for the simulated robot, because propeller_node always uses the same folder',
      );
    }
    return {
      robot,
      host,
      port,
      stateFolder: join(realFolder, 'status'),
      mapFolder: join(realFolder, 'rosmaps'),
      waypointFolder: join(realFolder, 'waypoints'),
      idleMinutes:
        idleFromEnv ??
        readIdleMinutes(join(realFolder, 'personalDataForBehavior.json')),
    };
  }
  if (robot !== 'simulated') {
    throw new Error(`ROBOT_WEB_ROBOT must be simulated or ros, not ${robot}`);
  }

  const stateFolder = resolve(
    env.ROBOT_WEB_STATE_FOLDER ??
      join(tmpdir(), `robot-web-${userInfo().username}`),
  );
  // It must never release or stop the real one.
  if (`${stateFolder}${sep}`.startsWith(`${realFolder}${sep}`)) {
    throw new Error(`A simulated robot must not use ${realFolder}`);
  }
  return {
    robot,
    host,
    port,
    stateFolder,
    mapFolder: join(stateFolder, 'maps'),
    waypointFolder: join(stateFolder, 'waypoints'),
    idleMinutes: idleFromEnv ?? readIdleMinutes(null),
  };
}
