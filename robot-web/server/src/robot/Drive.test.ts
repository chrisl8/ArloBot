import { mkdtempSync, rmSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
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

const speed = () => state.get().speed;
const wait = (ms: number) => vi.advanceTimersByTimeAsync(ms);
const send = (
  linear: number,
  { browser = 'phone', angular = 0, stateTime = state.get().time } = {},
) => drive.drive(browser, { type: 'drive', linear, angular, stateTime });

/** Holds the joystick like the web page does, and returns the last reply. */
async function hold(ms: number, linear = 0.2, browser = 'phone') {
  let reply = send(linear, { browser });
  for (let time = 0; time < ms; time += 100) {
    await wait(100);
    reply = send(linear, { browser });
  }
  return reply;
}

beforeEach(async () => {
  vi.useFakeTimers();
  vi.spyOn(console, 'error').mockImplementation(() => {});
  folder = mkdtempSync(join(tmpdir(), 'robot-web-test-'));
  const file = new StopFile(folder);
  robot = new SimulatedRobot(file);
  state = new StateStore(robot);
  emergencyStop = new EmergencyStop(robot, state, file);
  drive = new Drive(
    robot,
    state,
    new Navigation(robot, state, () => drive.active),
  );
  robot.start();
  await wait(1000);
});

afterEach(() => {
  drive.close();
  emergencyStop.close();
  robot.close();
  state.close();
  rmSync(folder, { recursive: true, force: true });
  vi.restoreAllMocks();
  vi.useRealTimers();
});

it('moves while the joystick is held and stops when it is let go', async () => {
  expect(await hold(2000)).toEqual({ ok: true });
  expect(speed()).toEqual({ linear: 0.2, angular: 0 });
  send(0);
  await wait(100);
  expect(speed()).toEqual({ linear: 0, angular: 0 });
});

it('limits the speed', async () => {
  send(-9, { angular: 9 });
  await wait(100);
  expect(speed()).toEqual({ linear: -0.5, angular: 1 });
});

it('sends one zero when the commands stop, and then leaves Nav2 alone', async () => {
  await hold(500);
  const sent = vi.spyOn(robot, 'drive');
  await wait(3000);
  expect(sent.mock.calls).toEqual([[0, 0]]);
});

it('stops when the browser goes away', async () => {
  await hold(500);
  drive.letGo('phone');
  await wait(100);
  expect(speed()?.linear).toBe(0);
});

it('refuses movement based on an old or unknown state, but always accepts a zero', async () => {
  const old = state.get().time;
  await wait(600);
  expect(send(0.2, { stateTime: old })).toMatchObject({ ok: false });
  expect(send(0.2, { stateTime: old + 1e6 })).toMatchObject({ ok: false });
  await wait(100);
  expect(speed()?.linear).toBe(0);

  await hold(200);
  expect(send(0, { stateTime: old })).toEqual({ ok: true });
  await wait(100);
  expect(speed()?.linear).toBe(0);
});

it('carries on after a short gap, but not after a long one until the joystick is let go', async () => {
  await hold(500);
  await wait(700);
  expect(speed()?.linear).toBe(0);
  expect(await hold(200)).toEqual({ ok: true });
  expect(speed()?.linear).toBe(0.2);

  await wait(1500);
  expect(await hold(1000)).toMatchObject({ ok: false });
  expect(speed()?.linear).toBe(0);
  send(0);
  expect(await hold(200)).toEqual({ ok: true });
  expect(speed()?.linear).toBe(0.2);
});

it('does not move after STOP and Resume until the joystick is let go', async () => {
  await hold(500);
  await emergencyStop.stop();
  await wait(100);
  expect(speed()?.linear).toBe(0);
  // No commands arrive in between, as with a bad connection.
  expect(await emergencyStop.resume()).toEqual({ ok: true });
  expect(await hold(1000)).toMatchObject({ ok: false });
  expect(speed()?.linear).toBe(0);
  send(0);
  expect(await hold(200)).toEqual({ ok: true });
  expect(speed()?.linear).toBe(0.2);
});

it('a joystick first touched while stopped does nothing after Resume', async () => {
  await emergencyStop.stop();
  expect(await hold(200)).toMatchObject({ ok: false });
  await emergencyStop.resume();
  expect(await hold(500)).toMatchObject({ ok: false });
  expect(speed()?.linear).toBe(0);
});

it('does not drive a robot that does not say whether it is stopped', async () => {
  robot.control({ silent: true });
  await wait(5000);
  expect(send(0.2)).toMatchObject({ ok: false });
});

it('lets one browser drive at a time', async () => {
  await hold(200);
  expect(send(-0.2, { browser: 'laptop' })).toMatchObject({ ok: false });
  send(0, { browser: 'laptop' });
  await hold(200);
  expect(speed()?.linear).toBe(0.2);
  // A joystick held while waiting must not take over when the first lets go.
  send(-0.2, { browser: 'laptop' });
  send(0);
  expect(await hold(300, -0.2, 'laptop')).toMatchObject({ ok: false });
  expect(speed()?.linear).toBe(0);
  send(0, { browser: 'laptop' });
  expect(await hold(300, -0.2, 'laptop')).toEqual({ ok: true });
});

it('cancels navigation, so the robot stays put when the joystick is let go', async () => {
  robot.control({ navigating: true });
  await hold(300);
  send(0);
  await wait(3000);
  expect(robot.controls.navigating).toBe(false);
  expect(speed()?.linear).toBe(0);
});

it('a failure to send does not break STOP', async () => {
  await hold(200);
  vi.spyOn(robot, 'drive').mockImplementation(() => {
    throw new Error('broken');
  });
  expect(await emergencyStop.stop()).toEqual({ ok: true });
  expect(state.get().stop.confirmed).toBe(true);
});
