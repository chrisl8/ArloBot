import { mkdtempSync, rmSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import type { Pose } from '@robot-web/shared';
import { afterEach, beforeEach, expect, it, vi } from 'vitest';
import { Drive } from './Drive.ts';
import { EmergencyStop } from './EmergencyStop.ts';
import { Navigation } from './Navigation.ts';
import { SimulatedRobot } from './SimulatedRobot.ts';
import { StateStore } from './StateStore.ts';
import { StopFile } from './StopFile.ts';

let folder: string;
let robot: SimulatedRobot;
let state: StateStore;
let emergencyStop: EmergencyStop;
let drive: Drive;
let navigation: Navigation;

const wait = (ms: number) => vi.advanceTimersByTimeAsync(ms);
const ahead: Pose = { x: 2, y: 0, heading: 1 };
const go = (goal = ahead, stateTime = state.get().time) =>
  navigation.go({ type: 'navigate', goal, stateTime });
const status = () => state.get().navigation?.status;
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
  await wait(5000);
  expect(state.get().position).toEqual(position);
  expect(state.get().speed).toEqual({ linear: 0, angular: 0 });
}

beforeEach(async () => {
  vi.useFakeTimers();
  vi.spyOn(console, 'error').mockImplementation(() => {});
  folder = mkdtempSync(join(tmpdir(), 'robot-web-test-'));
  const file = new StopFile(folder);
  robot = new SimulatedRobot(file);
  state = new StateStore(robot);
  emergencyStop = new EmergencyStop(robot, state, file);
  navigation = new Navigation(robot, state, () => drive.active);
  drive = new Drive(robot, state, navigation);
  robot.start();
  await wait(1000);
});

afterEach(async () => {
  drive.close();
  await navigation.close();
  emergencyStop.close();
  robot.close();
  state.close();
  rmSync(folder, { recursive: true, force: true });
  vi.restoreAllMocks();
  vi.useRealTimers();
});

it('goes there, and says how far it still is', async () => {
  expect(go()).toEqual({ ok: true });
  expect(status()).toBe('starting');
  await wait(2000);
  expect(status()).toBe('going');
  expect(state.get().navigation?.distance).toBeGreaterThan(1);
  await wait(15_000);
  expect(status()).toBe('arrived');
  const { position } = state.get();
  expect(position?.x).toBeCloseTo(2, 0);
  expect(position?.heading).toBeCloseTo(1, 0);
  await expectToStayPut();
});

it('finds its way through a door', async () => {
  go({ x: 0, y: 3, heading: 0 });
  await wait(60_000);
  expect(status()).toBe('arrived');
  expect(state.get().position?.y).toBeCloseTo(3, 0);
});

it('says why it did not get there', async () => {
  robot.control({ noPath: true });
  go();
  await wait(1000);
  expect(state.get().navigation).toMatchObject({
    status: 'failed',
    reason: expect.stringContaining('no way') as string,
  });
  robot.control({ noPath: false, navigationSilent: true });
  go();
  await wait(3000);
  expect(state.get().navigation).toMatchObject({
    status: 'failed',
    reason: 'no answer',
  });
});

it('refuses an old goal, and one from the future', () => {
  const { time } = state.get();
  expect(go(ahead, time - 3000)).toMatchObject({ ok: false });
  expect(go(ahead, time + 1000)).toMatchObject({ ok: false });
  expect(status()).toBeUndefined();
});

it('refuses while stopped, unknown, lost or already going somewhere', async () => {
  await emergencyStop.stop();
  expect(go()).toMatchObject({ ok: false });
  await emergencyStop.resume();
  robot.control({ silent: true });
  await wait(5000);
  expect(go()).toMatchObject({ ok: false });
  robot.control({ silent: false, lidarSilent: true });
  await wait(3000);
  expect(go()).toMatchObject({ ok: false });
  robot.control({ lidarSilent: false, navigating: true });
  await wait(500);
  expect(go()).toMatchObject({ ok: false });
  robot.control({ navigating: false });
  expect(go()).toEqual({ ok: true });
  expect(go()).toMatchObject({ ok: false });
});

it('refuses while somebody is driving', () => {
  expect(touchJoystick()).toEqual({ ok: true });
  expect(go()).toMatchObject({ ok: false });
});

it('STOP ends the trip, and Resume does not bring it back', async () => {
  go();
  await wait(3000);
  await emergencyStop.stop();
  await wait(100);
  expect(status()).toBe('cancelled');
  await emergencyStop.resume();
  await expectToStayPut();
});

it('STOP is sent before the goal is cancelled', async () => {
  go();
  await wait(3000);
  const stop = vi.spyOn(robot, 'setEmergencyStop');
  const cancel = vi.spyOn(robot, 'cancelNavigation');
  await emergencyStop.stop();
  expect(stop.mock.invocationCallOrder[0]).toBeLessThan(
    cancel.mock.invocationCallOrder[0] ?? 0,
  );
});

it.each(['STOP', 'the joystick', 'Cancel'])(
  '%s also ends a trip that Nav2 has not accepted yet',
  async (how) => {
    go();
    await wait(100);
    expect(status()).toBe('starting');
    if (how === 'STOP') {
      await emergencyStop.stop();
      await emergencyStop.resume();
    } else if (how === 'Cancel') {
      await navigation.cancel();
    } else {
      touchJoystick();
      drive.letGo('phone');
    }
    await wait(1000);
    expect(status()).toBe('cancelled');
    await expectToStayPut();
  },
);

it('touching the joystick ends the trip', async () => {
  go();
  await wait(3000);
  touchJoystick();
  await wait(100);
  drive.letGo('phone');
  expect(status()).toBe('cancelled');
  await expectToStayPut();
});

it('repeats a cancel that Nav2 did not answer', async () => {
  go();
  await wait(2000);
  robot.control({ navigationSilent: true });
  const reply = navigation.cancel();
  await wait(2500);
  expect(await reply).toMatchObject({ ok: false });
  expect(status()).toBe('cancelling');
  robot.control({ navigationSilent: false });
  await wait(1100);
  expect(status()).toBe('cancelled');
});

it('ends when the robot goes quiet', async () => {
  go();
  await wait(2000);
  robot.control({ silent: true });
  await wait(6000);
  expect(status()).toBe('cancelled');
  robot.control({ silent: false });
  await expectToStayPut();
});

it('ends when ROS stops', async () => {
  go();
  await wait(2000);
  robot.control({ ros: false });
  expect(status()).toBe('failed');
  robot.control({ ros: true });
  await expectToStayPut();
});

it('shows and cancels a goal from somebody else', async () => {
  robot.control({ navigating: true });
  await wait(500);
  expect(state.get().navigation).toMatchObject({ goal: null, status: 'going' });
  expect(await navigation.cancel()).toEqual({ ok: true });
  expect(state.get().navigation).toBeNull();
  await expectToStayPut();
});

it('ends when the server is shut down', async () => {
  go();
  await wait(2000);
  await navigation.close();
  await expectToStayPut();
});
