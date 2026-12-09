import { mkdtempSync, rmSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { compose, type GridMap, type LidarScan } from '@robot-web/shared';
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { MapFeed } from './MapFeed.ts';
import { SimulatedRobot } from './SimulatedRobot.ts';
import { StateStore } from './StateStore.ts';
import { StopFile } from './StopFile.ts';

let folder: string;
let robot: SimulatedRobot;
let state: StateStore;
let feed: MapFeed;

const wait = (ms: number) => vi.advanceTimersByTimeAsync(ms);

async function drive(linear: number, angular: number, ms: number) {
  for (let time = 0; time < ms; time += 100) {
    robot.drive(linear, angular);
    await wait(100);
  }
  robot.drive(0, 0);
}

function cellAt(map: GridMap, x: number, y: number) {
  const column = Math.floor((x - map.x) / map.resolution);
  const row = Math.floor((y - map.y) / map.resolution);
  return map.cells[row * map.width + column];
}

/** How many of the points are on something that the map has too. */
function matching(map: GridMap, { position, points }: LidarScan) {
  let count = 0;
  for (let i = 0; i + 1 < points.length; i += 2) {
    const { x, y } = compose(position, {
      x: points[i] ?? 0,
      y: points[i + 1] ?? 0,
      heading: 0,
    });
    const near = [-0.05, 0, 0.05];
    if (near.some((a) => near.some((b) => cellAt(map, x + a, y + b) === 100))) {
      count += 1;
    }
  }
  return count / (points.length / 2);
}

beforeEach(() => {
  vi.useFakeTimers();
  folder = mkdtempSync(join(tmpdir(), 'robot-web-test-'));
  robot = new SimulatedRobot(new StopFile(folder));
  state = new StateStore(robot);
  feed = new MapFeed(robot);
  robot.start();
});

afterEach(() => {
  robot.close();
  feed.close();
  state.close();
  rmSync(folder, { recursive: true, force: true });
  vi.useRealTimers();
});

describe('position', () => {
  it('follows the driving', async () => {
    await drive(0.5, 0, 2000);
    await drive(0, 1, 1000);
    const { position } = state.get();
    expect(position?.x).toBeCloseTo(1, 1);
    expect(position?.y).toBeCloseTo(0, 1);
    expect(position?.heading).toBeCloseTo(1, 1);
  });

  it('is unknown when the lidar stops, also if the rest goes on', async () => {
    await wait(500);
    robot.control({ lidarSilent: true });
    await wait(2500);
    expect(state.get().position).toBeNull();
    expect(state.get().speed).not.toBeNull();
  });

  it('is unknown at once when ROS stops', async () => {
    await wait(500);
    robot.control({ ros: false });
    expect(state.get().position).toBeNull();
  });
});

describe('map', () => {
  it('only comes while somebody is watching', async () => {
    await wait(2000);
    expect(feed.map).toBeNull();
    feed.watch('a', true);
    feed.watch('b', true);
    await wait(2000);
    expect(feed.map).not.toBeNull();
    expect(feed.scan).not.toBeNull();
    feed.watch('a', false);
    await wait(500);
    expect(feed.map).not.toBeNull();
    feed.watch('b', false);
    expect(feed.map).toBeNull();
    expect(feed.scan).toBeNull();
  });

  it('is only sent when it changed', async () => {
    feed.watch('a', true);
    await wait(2000);
    const sent = vi.fn();
    feed.on('map', sent);
    await wait(5000);
    expect(sent).not.toHaveBeenCalled();
    await drive(0.5, 0, 2000);
    expect(sent).toHaveBeenCalled();
  });

  it('matches what the lidar sees, also while turning', async () => {
    feed.watch('a', true);
    await drive(0.3, 1, 3000);
    await wait(1500);
    const { map, scan } = feed;
    expect(map && scan && matching(map, scan)).toBeGreaterThan(0.95);
  });

  it('forgets the map and the lidar points when they stop coming', async () => {
    feed.watch('a', true);
    await wait(2000);
    robot.control({ lidarSilent: true });
    await wait(3000);
    expect(feed.scan).toBeNull();
    await wait(15_000);
    expect(feed.map).toBeNull();
  });

  it('starts again where the robot is when ROS starts', async () => {
    await drive(0.5, 0, 2000);
    robot.control({ ros: false });
    robot.control({ ros: true });
    await wait(200);
    expect(state.get().position).toEqual({ x: 0, y: 0, heading: 0 });
  });
});
