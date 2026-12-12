import type { Job, MapWaypoints, RobotState } from '@robot-web/shared';
import { describe, expect, it } from 'vitest';
import {
  idleText,
  jobText,
  lastIdleStopText,
  startProblem,
  timeLeft,
} from './tasksView';

const home = { x: 0, y: 0, heading: 0 };
const state: RobotState = {
  time: 100_000,
  simulated: true,
  rosConnected: true,
  ros: { status: 'running', log: [] },
  stop: { requested: false, confirmed: false },
  status: null,
  speed: null,
  position: home,
  lidar: true,
  navigation: null,
  map: { loaded: { name: 'house', mode: 'using' }, task: null, result: null },
  idle: { minutes: 15, pausedUntil: null, stopsAt: null, lastStop: null },
  job: null,
  lastJob: null,
  goHome: { on: false, minutes: 5, startsAt: null },
};
const two: MapWaypoints = {
  map: 'house',
  places: [
    { name: 'Home', position: home },
    { name: 'Kitchen', position: { x: 2, y: 1, heading: 0 } },
  ],
};
const onlyHome: MapWaypoints = { map: 'house', places: [two.places![0]!] };
const wander = { kind: 'wander', waitSeconds: 60 } as const;
const patrol = (places: string[], repeat = false) =>
  ({ kind: 'patrol', places, repeat, waitSeconds: 60 }) as const;
const job: Job = {
  kind: 'patrol',
  status: 'waiting',
  place: 'Kitchen',
  waitUntil: 142_000,
  step: 1,
  steps: 3,
  lap: 2,
};

describe('jobText', () => {
  it('says where it is going, or how long it still waits', () => {
    expect(jobText({ ...job, kind: 'wander', status: 'going' }, state)).toBe(
      'Going to Kitchen',
    );
    expect(jobText(job, state)).toBe(
      'Waiting at Kitchen, 0:42 left (stop 2 of 3, round 2)',
    );
    expect(timeLeft(state.time - 5000, state)).toBe('0:00');
  });
});

describe('startProblem', () => {
  it('allows a wander only with a second waypoint', () => {
    expect(startProblem(true, state, two, wander)).toBeNull();
    expect(startProblem(true, state, onlyHome, wander)).toMatch(/waypoint/);
  });

  it('needs stops for a patrol, and 2 to repeat it', () => {
    expect(startProblem(true, state, two, patrol([]))).toMatch(/Choose/);
    expect(startProblem(true, state, two, patrol(['Kitchen']))).toBeNull();
    expect(startProblem(true, state, two, patrol(['Kitchen'], true))).toMatch(
      /2 stops/,
    );
  });

  it('refuses while stopped, without a saved map, or while busy', () => {
    const stopped = { ...state, stop: { requested: true, confirmed: true } };
    expect(startProblem(true, stopped, two, wander)).toMatch(/Resume/);
    expect(startProblem(false, state, two, wander)).toMatch(/connection/);
    const unsaved = {
      ...state,
      map: { ...state.map, loaded: { name: null, mode: 'using' as const } },
    };
    expect(startProblem(true, unsaved, null, wander)).toMatch(/saved map/);
    expect(startProblem(true, { ...state, job }, two, wander)).toMatch(
      /already/,
    );
  });
});

describe('idleText', () => {
  it('counts down, or says why it does not', () => {
    const idle = (changes: Partial<RobotState['idle']>) => ({
      ...state,
      idle: { ...state.idle, ...changes },
    });
    expect(idleText(idle({ stopsAt: 160_000 }))).toBe(
      'ROS stops in 1:00, unless the robot is driven',
    );
    expect(idleText(idle({ pausedUntil: 200_000 }))).toMatch(/^Paused until/);
    expect(idleText(idle({ minutes: 0 }))).toMatch(/never/);
    expect(idleText({ ...state, ros: { status: 'stopped', log: [] } })).toBe(
      'ROS is not running',
    );
    expect(lastIdleStopText(state)).toBeNull();
    expect(lastIdleStopText(idle({ lastStop: 50_000 }))).toMatch(
      /after 15 minutes without driving$/,
    );
  });
});
