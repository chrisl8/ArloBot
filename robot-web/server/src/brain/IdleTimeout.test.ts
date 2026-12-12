import { mkdtempSync, rmSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import type { CommandReply, Ros } from '@robot-web/shared';
import { afterEach, beforeEach, expect, it, vi } from 'vitest';
import { SimulatedRobot } from '../robot/SimulatedRobot.ts';
import { StateStore } from '../robot/StateStore.ts';
import { StopFile } from '../robot/StopFile.ts';
import { IdleTimeout, PAUSE_MS } from './IdleTimeout.ts';

const MINUTE = 60_000;
const wait = (ms: number) => vi.advanceTimersByTimeAsync(ms);

let folder: string;
let robot: SimulatedRobot;
let state: StateStore;
let idle: IdleTimeout | undefined;
const stop = vi.fn<() => Promise<CommandReply>>();

const rosIs = (status: Ros['status']) => state.setRos({ status, log: [] });
const start = (minutes = 15) => {
  idle = new IdleTimeout(robot, state, { stop }, minutes);
  return idle;
};

beforeEach(() => {
  vi.useFakeTimers();
  vi.spyOn(console, 'log').mockImplementation(() => {});
  vi.spyOn(console, 'error').mockImplementation(() => {});
  folder = mkdtempSync(join(tmpdir(), 'robot-web-test-'));
  robot = new SimulatedRobot(new StopFile(folder));
  state = new StateStore(robot);
  robot.start();
  stop.mockReset().mockImplementation(() => {
    rosIs('stopping');
    return Promise.resolve({ ok: true });
  });
  rosIs('running');
});

afterEach(() => {
  idle?.close();
  idle = undefined;
  robot.close();
  state.close();
  vi.useRealTimers();
  vi.restoreAllMocks();
  rmSync(folder, { recursive: true, force: true });
});

it('stops ROS after the set time without driving, and not before', async () => {
  start();
  const { stopsAt } = state.get().idle;
  expect(stopsAt).toBeCloseTo(performance.now() + 15 * MINUTE, -3);
  await wait(15 * MINUTE - 2000);
  expect(stop).not.toHaveBeenCalled();
  await wait(2000);
  expect(stop).toHaveBeenCalledOnce();
  expect(state.get().idle.lastStop).not.toBeNull();
  expect(state.get().idle.stopsAt).toBeNull();
  await wait(30 * MINUTE);
  expect(stop).toHaveBeenCalledOnce();
});

it('shows no new countdown while ROS has yet to show that it is stopping', async () => {
  // As on the robot: the reply comes first, and ROS shows as running for a moment.
  stop.mockImplementation(() => {
    setTimeout(() => rosIs('stopping'), 3000);
    return Promise.resolve({ ok: true });
  });
  start(1);
  await wait(MINUTE);
  expect(stop).toHaveBeenCalledOnce();
  for (let second = 0; second < 4; second++) {
    expect(state.get().idle.stopsAt).toBeNull();
    await wait(1000);
  }
  rosIs('stopped');
  rosIs('running');
  await wait(1000);
  expect(state.get().idle.stopsAt).not.toBeNull();
});

it('counts again from every speed command', async () => {
  start();
  await wait(10 * MINUTE);
  robot.drive(0.1, 0); // Also counts while the robot is stopped
  await wait(10 * MINUTE);
  expect(stop).not.toHaveBeenCalled();
  await wait(5 * MINUTE + 1000);
  expect(stop).toHaveBeenCalledOnce();
});

it('waits while a job or a trip goes on', async () => {
  let busy = true;
  start().isBusy = () => busy;
  await wait(30 * MINUTE);
  expect(stop).not.toHaveBeenCalled();
  expect(state.get().idle.stopsAt).not.toBeNull();
  busy = false;
  state.setNavigation({
    status: 'going',
    goal: { x: 1, y: 0, heading: 0 },
    distance: null,
    reason: null,
  });
  await wait(30 * MINUTE);
  expect(stop).not.toHaveBeenCalled();
  state.setNavigation(null);
  await wait(15 * MINUTE + 1000);
  expect(stop).toHaveBeenCalledOnce();
});

it('only counts while ROS is running', async () => {
  rosIs('stopped');
  start();
  expect(state.get().idle.stopsAt).toBeNull();
  await wait(30 * MINUTE);
  rosIs('starting');
  await wait(5 * MINUTE);
  rosIs('running');
  await wait(14 * MINUTE);
  expect(stop).not.toHaveBeenCalled();
  await wait(MINUTE + 1000);
  expect(stop).toHaveBeenCalledOnce();
});

it('can be paused, and switches itself on 2 hours after the last command', async () => {
  const timeout = start();
  expect(timeout.pause(true)).toEqual({ ok: true });
  expect(state.get().idle.stopsAt).toBeNull();
  expect(state.get().idle.pausedUntil).toBeCloseTo(
    performance.now() + PAUSE_MS,
    -3,
  );
  await wait(PAUSE_MS / 2);
  timeout.browserActive();
  await wait(PAUSE_MS - 2000);
  expect(state.get().idle.pausedUntil).not.toBeNull();
  await wait(2000);
  expect(state.get().idle.pausedUntil).toBeNull();
  expect(stop).not.toHaveBeenCalled();
  // And then gives the whole time.
  await wait(15 * MINUTE + 1000);
  expect(stop).toHaveBeenCalledOnce();
});

it('gives the whole time when switched on again', async () => {
  const timeout = start();
  timeout.pause(true);
  await wait(30 * MINUTE);
  timeout.pause(false);
  await wait(14 * MINUTE);
  expect(stop).not.toHaveBeenCalled();
  await wait(MINUTE + 1000);
  expect(stop).toHaveBeenCalledOnce();
});

it('never stops ROS when set to 0', async () => {
  const timeout = start(0);
  expect(timeout.pause(true)).toMatchObject({ ok: false });
  await wait(PAUSE_MS);
  expect(stop).not.toHaveBeenCalled();
  expect(state.get().idle).toMatchObject({ minutes: 0, stopsAt: null });
});

it('tries again after the whole time if ROS does not stop', async () => {
  stop.mockResolvedValue({ ok: false, reason: 'ROS did not stop' });
  start(1);
  await wait(MINUTE + 1000);
  expect(stop).toHaveBeenCalledOnce();
  await wait(MINUTE - 2000);
  expect(stop).toHaveBeenCalledOnce();
  await wait(2000);
  expect(stop).toHaveBeenCalledTimes(2);
});
