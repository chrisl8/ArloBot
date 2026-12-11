import { mkdtempSync, rmSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import type { SensorReport } from '@robot-web/shared';
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { SensorFeed } from './SensorFeed.ts';
import { arloSensorsSchema } from './rosMessages.ts';
import { sensorLayout } from './sensorLayout.ts';
import { SimulatedRobot } from './SimulatedRobot.ts';
import { StateStore } from './StateStore.ts';
import { StopFile } from './StopFile.ts';

let folder: string;
let robot: SimulatedRobot;
let state: StateStore;
let feed: SensorFeed;
let reports: SensorReport[];

/** twoflower's board sets every LED itself, so this one has one free. */
const layout = {
  ...sensorLayout,
  leds: sensorLayout.leds.map((led, index) =>
    index === 3 ? { name: 'LED 4', setByBoard: false } : led,
  ),
};

const wait = (ms: number) => vi.advanceTimersByTimeAsync(ms);

beforeEach(() => {
  vi.useFakeTimers();
  folder = mkdtempSync(join(tmpdir(), 'robot-web-test-'));
  robot = new SimulatedRobot(new StopFile(folder), layout);
  state = new StateStore(robot);
  feed = new SensorFeed(robot, layout);
  reports = [];
  feed.on('report', (report) => reports.push(report));
  robot.start();
});

afterEach(() => {
  robot.close();
  feed.close();
  state.close();
  rmSync(folder, { recursive: true, force: true });
  vi.useRealTimers();
});

describe('sensor readings', () => {
  it('only come while somebody is watching', async () => {
    await wait(1000);
    expect(feed.report.readings).toBeNull();
    expect(reports).toHaveLength(0);
    feed.watch('a', true);
    feed.watch('b', true);
    await wait(1000);
    expect(feed.report.readings).not.toBeNull();
    expect(feed.report.ignored).not.toBeNull();
    feed.watch('a', false);
    await wait(500);
    expect(feed.report.readings).not.toBeNull();
    feed.watch('b', false);
    expect(feed.report.readings).toBeNull();
    expect(feed.report.ignored).toBeNull();
    await wait(200);
    const count = reports.length;
    await wait(1000);
    expect(reports).toHaveLength(count);
  });

  it('match the layout', async () => {
    feed.watch('a', true);
    await wait(500);
    const { readings } = feed.report;
    expect(feed.report.layout).toBe(layout);
    expect(readings?.ping).toHaveLength(layout.ping.length);
    expect(readings?.ir).toHaveLength(layout.ir.length);
    expect(readings?.floor).toHaveLength(layout.floor.length);
    expect(readings?.buttons).toHaveLength(layout.buttons.length);
    expect(readings?.leds).toHaveLength(layout.leds.length);
  });

  it('are sent at most 10 times a second', async () => {
    feed.watch('a', true);
    await wait(2000);
    expect(reports.length).toBeGreaterThan(10);
    expect(reports.length).toBeLessThanOrEqual(23);
  });

  it('are unknown a second after they stop', async () => {
    feed.watch('a', true);
    await wait(500);
    robot.control({ silent: true });
    await wait(500);
    expect(feed.report.readings).not.toBeNull();
    await wait(4000);
    expect(feed.report.readings).toBeNull();
    expect(reports.at(-1)?.readings).toBeNull();
    expect(feed.report.ignored).toBeNull();
  });

  it('show the simulated faults', async () => {
    feed.watch('a', true);
    robot.control({ stuckSensor: true, obstacle: true });
    await wait(500);
    expect(feed.report.readings?.ping[3]).toBe(21);
    expect(feed.report.readings?.ping[2]).toBeLessThan(10);
  });

  it('count each button press, also between reports', async () => {
    feed.watch('a', true);
    robot.control({ buttonHeld: true });
    await wait(1000);
    robot.control({ buttonHeld: false });
    await wait(500);
    // One per board report, which is every 100 ms.
    expect(feed.report.presses[0]).toBeGreaterThanOrEqual(9);
    expect(feed.report.presses.slice(1)).toEqual([0, 0, 0]);
  });

  it('show the gyro drifting while odometry does not', async () => {
    robot.control({ gyroDrift: true });
    await wait(60_000);
    const status = state.get().status;
    expect(status?.heading).toBe(0);
    expect(status?.gyro_heading).toBeCloseTo(0.3, 1);
  });
});

describe('LEDs', () => {
  it('can be switched when the board leaves them alone', async () => {
    feed.watch('a', true);
    await wait(200);
    expect(feed.report.readings?.leds[3]).toBe(0);
    expect(await feed.setLed(3, true)).toEqual({ ok: true });
    await wait(200);
    expect(feed.report.readings?.leds[3]).toBe(1);
  });

  it('are refused when the board sets them, or they do not exist', async () => {
    expect(await feed.setLed(2, true)).toMatchObject({ ok: false });
    expect(await new SensorFeed(robot).setLed(3, true)).toMatchObject({
      ok: false,
    });
    expect(await feed.setLed(9, true)).toMatchObject({ ok: false });
  });

  it('are refused without ROS', async () => {
    robot.control({ ros: false });
    expect(await feed.setLed(3, true)).toEqual({
      ok: false,
      reason: 'Unable to switch the LED: propeller_node is not running',
    });
  });
});

describe('arlo_sensors from ROS', () => {
  it('becomes plain numbers, with the time in ms', () => {
    const bytes = (...values: number[]) => Uint8Array.from(values);
    expect(
      arloSensorsSchema.parse({
        stamp: { sec: 12, nanosec: 500_000_000 },
        ping: bytes(21, 255),
        ir: bytes(0, 40),
        floor: bytes(1),
        buttons: bytes(0, 1),
        leds: bytes(1, 0),
      }),
    ).toEqual({
      time: 12_500,
      ping: [21, 255],
      ir: [0, 40],
      floor: [1],
      buttons: [0, 1],
      leds: [1, 0],
    });
  });
});
