import {
  isNavigating,
  isReplacingMap,
  type Job,
  type JobSettings,
  type MapWaypoints,
  type RobotState,
} from '@robot-web/shared';
import { driveView } from './driveView.ts';
import { noPositionText } from './mapView.ts';

/** A time in the server's clock as a clock time here, such as 21:40. */
export function clockTime(
  serverTime: number,
  state: RobotState,
  now = Date.now(),
): string {
  return new Date(now + serverTime - state.time).toLocaleTimeString([], {
    hour: '2-digit',
    minute: '2-digit',
  });
}

/** How long until a time in the server's clock, such as 4:05. */
export function timeLeft(serverTime: number, state: RobotState): string {
  const seconds = Math.max(0, Math.ceil((serverTime - state.time) / 1000));
  return `${Math.floor(seconds / 60)}:${String(seconds % 60).padStart(2, '0')}`;
}

export const jobNames: Record<Job['kind'], string> = {
  wander: 'Wander',
  patrol: 'Patrol',
  goHome: 'Go home when idle',
};

/** What the job is doing, such as "Waiting at Kitchen, 0:42 left". */
export function jobText(job: Job, state: RobotState): string {
  const doing =
    job.status === 'going'
      ? job.kind === 'goHome'
        ? `Going home, because nobody drove the robot`
        : `Going to ${job.place}`
      : `Waiting at ${job.place}${job.waitUntil === null ? '' : `, ${timeLeft(job.waitUntil, state)} left`}`;
  if (job.kind === 'patrol' && job.steps !== null) {
    const lap = job.lap > 1 ? `, round ${job.lap}` : '';
    return `${doing} (stop ${job.step + 1} of ${job.steps}${lap})`;
  }
  return doing;
}

/** Why the job can't start, or null if it can. The server has the same rules, and has the last word. */
export function startProblem(
  connected: boolean,
  state: RobotState | null,
  waypoints: MapWaypoints | null,
  settings: JobSettings,
): string | null {
  const { canDrive, reasons } = driveView(connected, state);
  if (!state || !canDrive) {
    return reasons[0] ?? 'The robot may not move';
  }
  if (state.job) {
    return 'A job is already going on';
  }
  if (state.map.loaded?.name == null || isReplacingMap(state.map)) {
    return 'Load a saved map first, on the Map screen';
  }
  if (!state.position) {
    return noPositionText(state);
  }
  if (isNavigating(state.navigation)) {
    return 'The robot is already going somewhere';
  }
  const names = waypoints?.places?.map(({ name }) => name) ?? [];
  if (settings.kind === 'wander') {
    return names.length < 2
      ? 'Save at least one waypoint besides Home first'
      : null;
  }
  if (settings.places.length === 0) {
    return 'Choose the places to visit';
  }
  if (settings.repeat && settings.places.length < 2) {
    return 'A patrol that repeats needs at least 2 stops';
  }
  return null;
}

/** When ROS will be stopped for being idle, or why it won't. */
export function idleText(state: RobotState): string {
  const { idle } = state;
  if (idle.minutes === 0) {
    return 'ROS is never stopped for being idle';
  }
  if (idle.pausedUntil !== null) {
    return `Paused until ${clockTime(idle.pausedUntil, state)}`;
  }
  if (idle.stopsAt !== null) {
    return `ROS stops in ${timeLeft(idle.stopsAt, state)}, unless the robot is driven`;
  }
  if (state.ros.status === 'running') {
    return 'ROS keeps running while the robot is busy';
  }
  return 'ROS is not running';
}

/** When the last idle stop was. */
export function lastIdleStopText(state: RobotState): string | null {
  const { lastStop, minutes } = state.idle;
  return lastStop === null
    ? null
    : `ROS was stopped at ${clockTime(lastStop, state)} after ${minutes} minutes without driving`;
}
