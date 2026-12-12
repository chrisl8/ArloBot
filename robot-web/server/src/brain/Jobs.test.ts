import { mkdtempSync, rmSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import type { JobSettings, Pose } from '@robot-web/shared';
import { afterEach, beforeEach, expect, it, vi } from 'vitest';
import { Drive } from '../robot/Drive.ts';
import { EmergencyStop } from '../robot/EmergencyStop.ts';
import { MapFiles } from '../robot/MapFiles.ts';
import { Navigation } from '../robot/Navigation.ts';
import { SimulatedRobot } from '../robot/SimulatedRobot.ts';
import { StateStore } from '../robot/StateStore.ts';
import { StopFile } from '../robot/StopFile.ts';
import { WaypointControl } from '../robot/WaypointControl.ts';
import { Jobs } from './Jobs.ts';

let folder: string;
let robot: SimulatedRobot;
let state: StateStore;
let emergencyStop: EmergencyStop;
let drive: Drive;
let navigation: Navigation;
let waypoints: WaypointControl;
let jobs: Jobs;
/** Every place that a job set off to, in order. */
let visited: string[];

const wait = (ms: number) => vi.advanceTimersByTimeAsync(ms);
/** Waits until it is true, and fails if it never is. */
async function until(what: () => boolean, ms = 60_000) {
  for (let waited = 0; !what(); waited += 100) {
    if (waited > ms) {
      throw new Error('It never happened');
    }
    await wait(100);
  }
}
const near: Pose = { x: 1, y: 0, heading: 0 };
const far: Pose = { x: 2, y: 0, heading: 0 };
const wander: JobSettings = { kind: 'wander', waitSeconds: 2 };
const patrol = (places: string[], repeat = false): JobSettings => ({
  kind: 'patrol',
  places,
  repeat,
  waitSeconds: 2,
});
const start = (settings: JobSettings, stateTime = state.get().time) =>
  jobs.start(settings, stateTime);
const useMap = (name: string | null) =>
  state.setMapStatus({
    loaded: { name, mode: 'using' },
    task: null,
    result: null,
  });
const job = () => state.get().job;
const lastJob = () => state.get().lastJob;
const touchJoystick = () =>
  drive.drive('phone', {
    type: 'drive',
    linear: 0.1,
    angular: 0,
    stateTime: state.get().time,
  });

async function expectToStayPut() {
  await wait(600);
  const { position } = state.get();
  await wait(10_000);
  expect(state.get().position).toEqual(position);
  expect(job()).toBeNull();
}

beforeEach(async () => {
  vi.useFakeTimers();
  vi.spyOn(console, 'error').mockImplementation(() => {});
  vi.spyOn(console, 'log').mockImplementation(() => {});
  folder = mkdtempSync(join(tmpdir(), 'robot-web-test-'));
  const file = new StopFile(folder);
  robot = new SimulatedRobot(file);
  state = new StateStore(robot);
  emergencyStop = new EmergencyStop(robot, state, file);
  navigation = new Navigation(robot, state, () => drive.active);
  drive = new Drive(robot, state, navigation);
  waypoints = new WaypointControl(
    state,
    new MapFiles(join(folder, 'maps'), join(folder, 'waypoints')),
  );
  useMap('house');
  waypoints.save('house', 'Near', near, false);
  waypoints.save('house', 'Far', far, false);
  // Always the first choice, so that a wander is predictable.
  jobs = new Jobs(
    state,
    navigation,
    waypoints,
    robot,
    () => drive.active,
    () => 0,
  );
  visited = [];
  state.on('change', () => {
    const now = job();
    if (now?.status === 'going' && visited.at(-1) !== now.place) {
      visited.push(now.place);
    }
  });
  robot.start();
  await wait(1000);
});

afterEach(async () => {
  jobs.close();
  waypoints.close();
  drive.close();
  await navigation.close();
  emergencyStop.close();
  robot.close();
  state.close();
  vi.useRealTimers();
  vi.restoreAllMocks();
  rmSync(folder, { recursive: true, force: true });
});

it('wanders, waiting at each place, and never goes back to where it just was', async () => {
  expect(start(wander)).toEqual({ ok: true });
  expect(job()).toMatchObject({ kind: 'wander', status: 'going' });
  await until(() => job()?.status === 'waiting');
  expect(job()?.waitUntil).toBeGreaterThan(state.get().time);
  await wait(60_000);
  expect(visited.length).toBeGreaterThanOrEqual(3);
  // Home is where it starts, so it doesn't go there first.
  expect(visited[0]).not.toBe('Home');
  for (let index = 1; index < visited.length; index++) {
    expect(visited[index]).not.toBe(visited[index - 1]);
  }
  expect(jobs.busy).toBe(true);
});

it('refuses to wander with fewer than 2 waypoints, or without a saved map', () => {
  waypoints.delete('house', 'Near');
  waypoints.delete('house', 'Far');
  expect(start(wander)).toMatchObject({ ok: false });
  useMap(null);
  expect(start(patrol(['Home']))).toMatchObject({
    ok: false,
    reason: 'Load a saved map first',
  });
  expect(job()).toBeNull();
  expect(lastJob()).toBeNull();
});

it('refuses a Start from an old state, a missing waypoint, or a second job', () => {
  expect(start(wander, state.get().time - 3000)).toMatchObject({ ok: false });
  expect(start(patrol(['Near', 'Attic']))).toMatchObject({
    ok: false,
    reason: 'There is no waypoint Attic',
  });
  expect(start(wander)).toEqual({ ok: true });
  expect(start(wander)).toMatchObject({ ok: false });
});

it('patrols in order, once', async () => {
  expect(start(patrol(['Far', 'Near', 'Home']))).toEqual({ ok: true });
  expect(job()).toMatchObject({ place: 'Far', step: 0, steps: 3, lap: 1 });
  await wait(90_000);
  expect(visited).toEqual(['Far', 'Near', 'Home']);
  expect(job()).toBeNull();
  expect(lastJob()).toMatchObject({
    kind: 'patrol',
    ok: true,
    text: 'Patrol done',
  });
});

it('repeats a patrol, and skips a waypoint that was deleted', async () => {
  expect(start(patrol(['Near', 'Far', 'Home'], true))).toEqual({ ok: true });
  await wait(100);
  waypoints.delete('house', 'Far');
  await wait(120_000);
  expect(visited.slice(0, 4)).toEqual(['Near', 'Home', 'Near', 'Home']);
  expect(job()?.lap).toBeGreaterThan(1);
});

it('STOP ends the job, and Resume does not bring it back', async () => {
  start(wander);
  await wait(3000);
  await emergencyStop.stop();
  await wait(100);
  expect(job()).toBeNull();
  expect(lastJob()).toMatchObject({
    ok: false,
    text: 'Ended, because the robot stopped',
  });
  await emergencyStop.resume();
  await expectToStayPut();
});

it('ends when somebody drives, or cancels', async () => {
  start(wander);
  await wait(3000);
  expect(touchJoystick()).toEqual({ ok: true });
  await wait(100);
  expect(lastJob()?.text).toBe('Ended, because somebody drove the robot');
  drive.letGo('phone');
  await wait(5000);

  start(wander);
  await wait(3000);
  expect(jobs.cancel()).toEqual({ ok: true });
  expect(lastJob()?.text).toBe('Cancelled');
  await expectToStayPut();
});

it('Cancel on the Map screen ends it too', async () => {
  start(wander);
  await wait(3000);
  await navigation.cancel();
  await wait(1000);
  expect(job()).toBeNull();
  expect(lastJob()?.text).toBe('Ended, because the trip was cancelled');
});

it('Go on the Map screen ends a job that waits', async () => {
  start(wander);
  await until(() => job()?.status === 'waiting');
  jobs.personTookOver();
  expect(job()).toBeNull();
  await wait(10_000);
  expect(state.get().navigation?.status).not.toBe('going');
});

it('a failed trip ends the job, with the reason', async () => {
  robot.control({ noPath: true });
  start(wander);
  await wait(2000);
  expect(job()).toBeNull();
  expect(lastJob()).toMatchObject({
    ok: false,
    text: expect.stringContaining('There is no way to get there') as string,
  });
});

it('ends when the map is changed', async () => {
  start(wander);
  await wait(3000);
  useMap('garage');
  await wait(100);
  expect(lastJob()?.text).toBe('Ended, because the map was changed');
  await wait(2000);
  expect(state.get().navigation?.status).toBe('cancelled');
});

it('ends when ROS stops', async () => {
  start(wander);
  await wait(3000);
  robot.control({ ros: false });
  await wait(2000);
  expect(job()).toBeNull();
  expect(lastJob()?.ok).toBe(false);
});

it('goes home when idle, only if switched on and away from Home', async () => {
  expect(state.get().goHome.on).toBe(false);
  // At Home, so it stays.
  jobs.setGoHome(true, 1);
  await wait(120_000);
  expect(visited).toEqual([]);

  start(patrol(['Far']));
  await until(() => lastJob()?.text === 'Patrol done');
  expect(state.get().goHome.startsAt).not.toBeNull();
  await wait(55_000);
  expect(visited).toEqual(['Far']);
  await wait(10_000);
  expect(visited).toEqual(['Far', 'Home']);
  await until(() => lastJob()?.kind === 'goHome');
  expect(lastJob()).toMatchObject({ kind: 'goHome', ok: true });
  // Only once.
  await wait(120_000);
  expect(visited).toEqual(['Far', 'Home']);
});

it('driving puts off going home', async () => {
  start(patrol(['Far']));
  await until(() => lastJob() !== null);
  jobs.setGoHome(true, 1);
  await wait(50_000);
  touchJoystick();
  await wait(100);
  drive.letGo('phone');
  await wait(55_000);
  expect(visited).toEqual(['Far']);
  await wait(10_000);
  expect(visited).toEqual(['Far', 'Home']);
});

it('switches going home off when it fails, so it does not try again and again', async () => {
  start(patrol(['Far']));
  await until(() => lastJob() !== null);
  robot.control({ noPath: true });
  jobs.setGoHome(true, 1);
  await wait(65_000);
  expect(lastJob()).toMatchObject({ kind: 'goHome', ok: false });
  expect(state.get().goHome.on).toBe(false);
});
