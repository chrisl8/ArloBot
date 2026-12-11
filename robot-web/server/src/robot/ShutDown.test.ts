import { existsSync, mkdtempSync, rmSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { afterEach, beforeEach, expect, it, vi } from 'vitest';
import { EmergencyStop } from './EmergencyStop.ts';
import { ShutDown, SimulatedComputer, type Computer } from './ShutDown.ts';
import { SimulatedRobot } from './SimulatedRobot.ts';
import { StateStore } from './StateStore.ts';
import { StopFile } from './StopFile.ts';

let folder: string;
let robot: SimulatedRobot;
let state: StateStore;
let emergencyStop: EmergencyStop;

beforeEach(() => {
  vi.spyOn(console, 'error').mockImplementation(() => {});
  folder = mkdtempSync(join(tmpdir(), 'robot-web-test-'));
  const file = new StopFile(folder);
  robot = new SimulatedRobot(file);
  state = new StateStore(robot);
  emergencyStop = new EmergencyStop(robot, state, file);
  robot.start();
});

afterEach(() => {
  emergencyStop.close();
  robot.close();
  state.close();
  rmSync(folder, { recursive: true, force: true });
  vi.restoreAllMocks();
});

it('presses STOP before it turns the computer off', async () => {
  const computer = new SimulatedComputer();
  const powerOff = vi.spyOn(computer, 'powerOff');
  const stop = vi.spyOn(emergencyStop, 'stop');

  expect(await new ShutDown(computer, emergencyStop).run()).toEqual({
    ok: true,
  });
  expect(computer.poweredOff).toBe(true);
  expect(stop.mock.invocationCallOrder[0]).toBeLessThan(
    powerOff.mock.invocationCallOrder[0] ?? 0,
  );
  expect(existsSync(join(folder, 'STOP'))).toBe(true);
  expect(state.get().stop.requested).toBe(true);
});

it('says why the computer did not shut down', async () => {
  const computer: Computer = {
    powerOff: () => Promise.reject(new Error('sudo: a password is required')),
  };

  expect(await new ShutDown(computer, emergencyStop).run()).toEqual({
    ok: false,
    reason: 'The computer did not shut down: sudo: a password is required',
  });
  // STOP stays pressed.
  expect(state.get().stop.requested).toBe(true);
});

it('shuts down even if the robot does not answer STOP', async () => {
  const computer = new SimulatedComputer();
  vi.spyOn(emergencyStop, 'stop').mockResolvedValue({
    ok: false,
    reason: 'The robot did not stop: no answer',
  });

  expect(await new ShutDown(computer, emergencyStop).run()).toEqual({
    ok: true,
    warning: 'The robot did not stop: no answer',
  });
  expect(computer.poweredOff).toBe(true);
});
