import { mkdtempSync, rmSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { EmergencyStop } from './EmergencyStop.ts';
import { RosControl } from './RosControl.ts';
import type { RosService, ServiceReport } from './RosService.ts';
import { SimulatedRobot } from './SimulatedRobot.ts';
import { StateStore } from './StateStore.ts';
import { StopFile } from './StopFile.ts';
import { SystemdRosService } from './SystemdRosService.ts';

const wait = (ms: number) => vi.advanceTimersByTimeAsync(ms);

describe('RosControl', () => {
  let folder: string;
  let robot: SimulatedRobot;
  let state: StateStore;
  let emergencyStop: EmergencyStop;
  let control: RosControl;
  let report: ServiceReport | null;
  const service = {
    read: vi.fn<RosService['read']>(),
    start: vi.fn<RosService['start']>(),
    stop: vi.fn<RosService['stop']>(),
    close: vi.fn<RosService['close']>(),
  };

  const status = () => state.get().ros.status;
  /** Changes what the service says, and waits until that has been read. */
  const serviceIs = async (
    serviceState: ServiceReport['state'],
    invocation = 'a',
    log: string[] = [],
  ) => {
    report = { state: serviceState, invocation, log };
    await wait(2000);
  };

  async function boot(
    serviceState: ServiceReport['state'],
    rosRunning: boolean,
  ) {
    report = { state: serviceState, invocation: 'a', log: [] };
    robot.start();
    robot.control({ ros: rosRunning });
    control.begin();
    await wait(0);
  }

  beforeEach(() => {
    vi.useFakeTimers();
    vi.spyOn(console, 'error').mockImplementation(() => {});
    folder = mkdtempSync(join(tmpdir(), 'robot-web-test-'));
    const file = new StopFile(folder);
    robot = new SimulatedRobot(file);
    state = new StateStore(robot);
    emergencyStop = new EmergencyStop(robot, state, file);
    service.read.mockReset().mockImplementation(() => Promise.resolve(report));
    service.start.mockReset().mockResolvedValue();
    service.stop.mockReset().mockResolvedValue();
    control = new RosControl(service, robot, state, emergencyStop);
  });

  afterEach(() => {
    control.close();
    emergencyStop.close();
    robot.close();
    state.close();
    vi.useRealTimers();
    vi.restoreAllMocks();
    rmSync(folder, { recursive: true, force: true });
  });

  it('follows a start and a stop', async () => {
    await boot('stopped', false);
    expect(status()).toBe('stopped');
    await serviceIs('active', 'b');
    expect(status()).toBe('starting');
    robot.control({ ros: true });
    expect(status()).toBe('running');
    await serviceIs('stopping', 'b');
    expect(status()).toBe('stopping');
    robot.control({ ros: false });
    await serviceIs('stopped', 'b');
    expect(status()).toBe('stopped');
  });

  it('says when a start takes too long, and recovers', async () => {
    await boot('stopped', false);
    await serviceIs('active', 'b');
    await wait(50_000);
    expect(status()).toBe('starting');
    await wait(12_000);
    expect(status()).toBe('notResponding');
    robot.control({ ros: true });
    expect(status()).toBe('running');
  });

  it('says when propeller_node disappears, even soon after a start', async () => {
    await boot('stopped', false);
    await serviceIs('active', 'b');
    robot.control({ ros: true });
    robot.control({ ros: false });
    expect(status()).toBe('notResponding');
    await serviceIs('active', 'c');
    expect(status()).toBe('starting');
  });

  it('finds ROS already running when the server starts', async () => {
    await boot('active', true);
    expect(status()).toBe('running');
    robot.control({ ros: false });
    expect(status()).toBe('notResponding');
  });

  it('shows the log of a failure', async () => {
    await boot('stopped', false);
    await serviceIs('failed', 'b', ['RPLIDAR missing!']);
    expect(state.get().ros).toEqual({
      status: 'failed',
      log: ['RPLIDAR missing!'],
    });
  });

  it('does not control ROS that is not the service', async () => {
    await boot('stopped', true);
    expect(status()).toBe('external');
    expect(await control.start()).toMatchObject({ ok: false });
    expect(await control.stop()).toMatchObject({
      ok: false,
      reason: expect.stringContaining('ros_kill.sh') as string,
    });
    expect(service.start).not.toHaveBeenCalled();
    expect(service.stop).not.toHaveBeenCalled();
    expect(state.get().stop.requested).toBe(false);
  });

  it('gives a crashed propeller_node time to disappear', async () => {
    await boot('active', true);
    await serviceIs('failed');
    expect(status()).toBe('failed');
    await wait(24_000);
    expect(status()).toBe('external');
  });

  it('says unknown without an answer', async () => {
    await boot('active', true);
    report = null;
    await wait(2000);
    expect(status()).toBeNull();
    expect(await control.start()).toMatchObject({ ok: false });
    expect(await control.stop()).toMatchObject({ ok: false });
  });

  it('starts ROS only if it is not running', async () => {
    await boot('active', true);
    expect(await control.start()).toEqual({ ok: true });
    expect(service.start).not.toHaveBeenCalled();
    await serviceIs('stopping');
    expect(await control.start()).toMatchObject({ ok: false });
    robot.control({ ros: false });
    await serviceIs('stopped');
    expect(await control.start()).toEqual({ ok: true });
    expect(service.start).toHaveBeenCalledOnce();
  });

  it('passes on why a start or stop was refused', async () => {
    await boot('stopped', false);
    service.start.mockRejectedValue(new Error('no'));
    expect(await control.start()).toEqual({
      ok: false,
      reason: 'ROS did not start: no',
    });
    await serviceIs('active', 'b');
    service.stop.mockRejectedValue(new Error('no'));
    expect(await control.stop()).toEqual({
      ok: false,
      reason: 'ROS did not stop: no',
    });
  });

  it('presses STOP before stopping ROS', async () => {
    await boot('active', true);
    robot.control({ driving: true });
    await wait(200);
    expect(state.get().speed?.linear).toBeGreaterThan(0);
    let stopState: unknown;
    service.stop.mockImplementation(() => {
      stopState = state.get().stop;
      return Promise.resolve();
    });
    expect(await control.stop()).toEqual({ ok: true });
    expect(stopState).toEqual({ requested: true, confirmed: true });
  });

  it('stops ROS even if the robot does not answer STOP', async () => {
    await boot('active', true);
    robot.control({ silent: true });
    const reply = control.stop();
    await wait(2500);
    expect(await reply).toEqual({
      ok: true,
      warning: 'The robot did not stop: no answer',
    });
    expect(service.stop).toHaveBeenCalledOnce();
  });
});

describe('SystemdRosService', () => {
  const answer = (activeState: string, loadState = 'loaded') =>
    `LoadState=${loadState}\nActiveState=${activeState}\nInvocationID=abc\n`;

  beforeEach(() => {
    vi.spyOn(console, 'error').mockImplementation(() => {});
  });
  afterEach(() => {
    vi.restoreAllMocks();
  });

  it.each([
    ['inactive', 'stopped'],
    ['activating', 'active'],
    ['active', 'active'],
    ['deactivating', 'stopping'],
  ])('reads %s as %s', async (activeState, expected) => {
    const service = new SystemdRosService(() =>
      Promise.resolve(answer(activeState)),
    );
    expect(await service.read()).toEqual({
      state: expected,
      invocation: 'abc',
      log: [],
    });
  });

  it('reads the log of a failure once, without colors', async () => {
    const run = vi.fn((program: string) =>
      Promise.resolve(
        program === 'systemctl'
          ? answer('failed')
          : '\u001b[31mRPLIDAR missing!\u001b[0m\n\nERROR\n',
      ),
    );
    const service = new SystemdRosService(run);
    const expected = {
      state: 'failed',
      invocation: 'abc',
      log: ['RPLIDAR missing!', 'ERROR'],
    };
    expect(await service.read()).toEqual(expected);
    expect(await service.read()).toEqual(expected);
    expect(
      run.mock.calls.filter(([program]) => program === 'journalctl'),
    ).toHaveLength(1);
  });

  it('gives null if the service is missing or systemd does not answer, and logs it once', async () => {
    const missing = new SystemdRosService(() =>
      Promise.resolve(answer('inactive', 'not-found')),
    );
    expect(await missing.read()).toBeNull();
    expect(await missing.read()).toBeNull();
    expect(console.error).toHaveBeenCalledOnce();
    const broken = new SystemdRosService(() =>
      Promise.reject(new Error('timed out')),
    );
    expect(await broken.read()).toBeNull();
  });

  it('never uses a command that ros_kill.sh would kill', async () => {
    const commands: string[] = [];
    const service = new SystemdRosService((program, args) => {
      commands.push([program, ...args].join(' '));
      return Promise.resolve(answer('failed'));
    });
    await service.read();
    await service.start();
    await service.stop();
    expect(commands).toHaveLength(4);
    for (const command of commands) {
      expect(command).not.toContain('ros');
    }
  });
});
