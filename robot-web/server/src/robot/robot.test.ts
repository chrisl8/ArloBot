import { existsSync, mkdtempSync, rmSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { EmergencyStop } from './EmergencyStop.ts';
import { SimulatedRobot } from './SimulatedRobot.ts';
import { StateStore } from './StateStore.ts';
import { StopFile } from './StopFile.ts';

let folder: string;
let robot: SimulatedRobot;
let state: StateStore;
let emergencyStop: EmergencyStop;

const stopFileExists = () => existsSync(join(folder, 'STOP'));
const speed = () => state.get().speed?.linear;
const wait = (ms: number) => vi.advanceTimersByTimeAsync(ms);

function boot() {
  const file = new StopFile(folder);
  robot = new SimulatedRobot(file);
  state = new StateStore(robot);
  emergencyStop = new EmergencyStop(robot, state, file);
  robot.start();
}

function shutDown() {
  emergencyStop.close();
  robot.close();
  state.close();
}

beforeEach(() => {
  vi.useFakeTimers();
  vi.spyOn(console, 'error').mockImplementation(() => {});
  folder = mkdtempSync(join(tmpdir(), 'robot-web-test-'));
  boot();
});

afterEach(() => {
  shutDown();
  rmSync(folder, { recursive: true, force: true });
  vi.restoreAllMocks();
  vi.useRealTimers();
});

describe('simulated robot', () => {
  it('stops half a second after drive commands dry up', async () => {
    robot.drive(0.3, 0);
    await wait(400);
    expect(speed()).toBe(0.3);
    await wait(300);
    expect(speed()).toBe(0);
  });

  it('starts stopped if a stop was saved', async () => {
    robot.control({ ros: false });
    writeFileSync(join(folder, 'STOP'), '');
    robot.control({ ros: true, driving: true });
    await wait(500);
    expect(state.get().stop.confirmed).toBe(true);
    expect(speed()).toBe(0);
  });
});

describe('freshness', () => {
  it('forgets everything when the robot goes quiet', async () => {
    await wait(500);
    expect(state.get()).toMatchObject({
      speed: { linear: 0 },
      status: { robot_battery_low: false },
      stop: { confirmed: false },
    });
    robot.control({ silent: true });
    await wait(5000);
    expect(state.get()).toMatchObject({
      rosConnected: true,
      speed: null,
      status: null,
      stop: { confirmed: null },
    });
  });

  it('forgets everything at once when ROS stops', async () => {
    await wait(500);
    robot.control({ ros: false });
    expect(state.get()).toMatchObject({
      rosConnected: false,
      speed: null,
      status: null,
      stop: { confirmed: null },
    });
  });
});

describe('emergency stop', () => {
  it('stops a moving robot and keeps it stopped', async () => {
    robot.control({ driving: true });
    await wait(500);
    expect(speed()).toBe(0.3);
    expect(await emergencyStop.stop()).toEqual({ ok: true });
    expect(state.get().stop).toEqual({ requested: true, confirmed: true });
    expect(stopFileExists()).toBe(true);
    await wait(3000);
    expect(speed()).toBe(0);
  });

  it('cancels navigation on stop, and again on resume, so resume never moves the robot', async () => {
    robot.control({ navigating: true });
    await wait(500);
    await emergencyStop.stop();
    expect(robot.controls.navigating).toBe(false);
    robot.control({ navigating: true });
    expect(await emergencyStop.resume()).toEqual({ ok: true });
    await wait(3000);
    expect(speed()).toBe(0);
    expect(state.get().stop).toEqual({ requested: false, confirmed: false });
    expect(stopFileExists()).toBe(false);
  });

  it('resumes after two seconds if Nav2 does not answer', async () => {
    await emergencyStop.stop();
    robot.control({ navigationSilent: true });
    const reply = emergencyStop.resume();
    await wait(1900);
    expect(state.get().stop.confirmed).toBe(true);
    await wait(200);
    expect(await reply).toEqual({ ok: true });
    expect(state.get().stop.confirmed).toBe(false);
  });

  it('a newer stop beats a resume in progress', async () => {
    await emergencyStop.stop();
    robot.control({ navigationSilent: true });
    const release = vi.spyOn(robot, 'setEmergencyStop');
    const resume = emergencyStop.resume();
    await wait(1000);
    await emergencyStop.stop();
    await wait(5000);
    expect(await resume).toMatchObject({ ok: false });
    expect(release).not.toHaveBeenCalledWith(false);
    expect(state.get().stop).toEqual({ requested: true, confirmed: true });
    expect(stopFileExists()).toBe(true);
  });

  it('reports a stop that got no answer, and repeats it until it works', async () => {
    robot.control({ silent: true });
    const reply = emergencyStop.stop();
    await wait(2500);
    expect(await reply).toMatchObject({ ok: false });
    robot.control({ silent: false, driving: true });
    await wait(1500);
    expect(state.get().stop.confirmed).toBe(true);
    expect(speed()).toBe(0);
  });

  it('never confirms a stop that the robot ignores, and keeps trying', async () => {
    robot.control({ ignoreStop: true });
    await emergencyStop.stop();
    expect(state.get().stop).toEqual({ requested: true, confirmed: false });
    robot.control({ ignoreStop: false });
    await wait(1500);
    expect(state.get().stop.confirmed).toBe(true);
  });

  it('never repeats a resume', async () => {
    await emergencyStop.stop();
    robot.control({ silent: true });
    const reply = emergencyStop.resume();
    await wait(2500);
    expect(await reply).toMatchObject({ ok: false });
    robot.control({ silent: false });
    await wait(5000);
    expect(state.get().stop).toEqual({ requested: false, confirmed: true });
  });

  it('works with ROS down, and the robot then starts stopped', async () => {
    robot.control({ ros: false });
    expect(await emergencyStop.stop()).toEqual({ ok: true });
    robot.control({ ros: true });
    expect(state.get().stop).toEqual({ requested: true, confirmed: true });
  });

  it('survives a server restart', async () => {
    await emergencyStop.stop();
    shutDown();
    boot();
    expect(state.get().stop).toEqual({ requested: true, confirmed: true });
  });

  it('still stops the robot if the request cannot be saved, and says so', async () => {
    vi.spyOn(StopFile.prototype, 'save').mockImplementation(() => {
      throw new Error('disk full');
    });
    expect(await emergencyStop.stop()).toMatchObject({
      ok: true,
      warning: expect.stringContaining('disk full') as string,
    });
    // The missing file must not look like a Resume from another program.
    await wait(5000);
    expect(state.get().stop).toEqual({ requested: true, confirmed: true });
  });
});

describe('a stop file shared with another program', () => {
  const addFile = () => writeFileSync(join(folder, 'STOP'), '');
  const removeFile = () => rmSync(join(folder, 'STOP'));

  it('stops when the file appears', async () => {
    robot.control({ driving: true });
    await wait(500);
    addFile();
    await wait(1100);
    expect(state.get().stop).toEqual({ requested: true, confirmed: true });
    expect(speed()).toBe(0);
  });

  it('does not stop the robot again after the other program resumes it', async () => {
    await emergencyStop.stop();
    removeFile();
    await robot.setEmergencyStop(false);
    const send = vi.spyOn(robot, 'setEmergencyStop');
    await wait(5000);
    expect(send).not.toHaveBeenCalled();
    expect(state.get().stop).toEqual({ requested: false, confirmed: false });
  });

  it('does not release the robot because the file has gone', async () => {
    await emergencyStop.stop();
    removeFile();
    await wait(5000);
    expect(state.get().stop).toEqual({ requested: false, confirmed: true });
  });

  it('a stop from the other program beats a resume in progress', async () => {
    await emergencyStop.stop();
    robot.control({ navigationSilent: true });
    const release = vi.spyOn(robot, 'setEmergencyStop');
    const resume = emergencyStop.resume();
    await wait(1950);
    addFile();
    await wait(3000);
    expect(await resume).toMatchObject({ ok: false });
    expect(release).not.toHaveBeenCalledWith(false);
    expect(state.get().stop).toEqual({ requested: true, confirmed: true });
  });
});
