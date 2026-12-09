import { mkdtempSync, rmSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { commandSchema, type Pose } from '@robot-web/shared';
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { Drive } from './Drive.ts';
import { MapControl } from './MapControl.ts';
import { MapFeed } from './MapFeed.ts';
import { MapFiles } from './MapFiles.ts';
import { Navigation } from './Navigation.ts';
import { SimulatedRobot } from './SimulatedRobot.ts';
import { StateStore } from './StateStore.ts';
import { StopFile } from './StopFile.ts';

let folder: string;
let robot: SimulatedRobot;
let state: StateStore;
let files: MapFiles;
let feed: MapFeed;
let navigation: Navigation;
let drive: Drive;
let maps: MapControl;

const wait = (ms: number) => vi.advanceTimersByTimeAsync(ms);
const zero: Pose = { x: 0, y: 0, heading: 0 };
const loaded = () => state.get().map.loaded;
const result = () => state.get().map.result;
const names = () => maps.maps.map(({ name }) => name);

async function move(linear: number, angular: number, ms: number) {
  for (let time = 0; time < ms; time += 100) {
    robot.drive(linear, angular);
    await wait(100);
  }
  robot.drive(0, 0);
  await wait(600);
}

async function save(name: string) {
  expect(maps.save(name, false)).toEqual({ ok: true });
  await wait(1000);
  expect(result()).toMatchObject({ ok: true });
}

async function restartRos() {
  robot.control({ ros: false });
  robot.control({ ros: true });
  await wait(1000);
}

function createControl() {
  maps = new MapControl(robot, state, files, feed, navigation, drive);
}

beforeEach(async () => {
  vi.useFakeTimers();
  folder = mkdtempSync(join(tmpdir(), 'robot-web-test-'));
  robot = new SimulatedRobot(new StopFile(folder));
  state = new StateStore(robot);
  files = new MapFiles(join(folder, 'maps'), join(folder, 'waypoints'));
  feed = new MapFeed(robot);
  navigation = new Navigation(robot, state, () => drive.active);
  drive = new Drive(robot, state, navigation);
  createControl();
  robot.start();
  await wait(1000);
});

afterEach(async () => {
  maps.close();
  drive.close();
  await navigation.close();
  robot.close();
  feed.close();
  state.close();
  rmSync(folder, { recursive: true, force: true });
  vi.useRealTimers();
});

describe('saving', () => {
  it('gives the map a name and a Home', async () => {
    expect(loaded()).toEqual({ name: null, mode: 'mapping' });
    maps.save('house', false);
    expect(state.get().map.task).toBe('saving');
    await wait(1000);
    expect(state.get().map.task).toBeNull();
    expect(loaded()).toEqual({ name: 'house', mode: 'mapping' });
    expect(names()).toEqual(['house']);
    expect(files.readWaypoints('house')).toEqual({ Home: zero });
  });

  it('only replaces a map when asked to', async () => {
    await save('house');
    expect(maps.save('house', false)).toMatchObject({ ok: false });
    expect(maps.save('house', true)).toEqual({ ok: true });
  });

  it('notices that nothing was written, and keeps the old map', async () => {
    await save('house');
    robot.control({ failSave: true });
    maps.save('house', true);
    await wait(1000);
    expect(result()).toMatchObject({ ok: false });
    expect(names()).toEqual(['house']);
    maps.save('other', false);
    await wait(1000);
    expect(names()).toEqual(['house']);
    expect(loaded()?.name).toBe('house');
  });

  it('copies the waypoints to a new name', async () => {
    await save('house');
    const waypoints = { Home: zero, Kitchen: { x: 1, y: 2, heading: 0 } };
    files.writeWaypoints('house', waypoints);
    await save('house2');
    expect(files.readWaypoints('house2')).toEqual(waypoints);
  });

  it('is refused while the map is only used', async () => {
    await save('house');
    maps.load('house');
    await wait(2000);
    expect(maps.save('other', false)).toMatchObject({ ok: false });
  });

  it('never lists an incomplete map', async () => {
    await save('house');
    writeFileSync(files.path('half') + '.posegraph', 'something');
    writeFileSync(files.path('empty') + '.posegraph', 'something');
    writeFileSync(files.path('empty') + '.data', '');
    writeFileSync(files.path('bad name') + '.posegraph', 'something');
    writeFileSync(files.path('bad name') + '.data', 'something');
    expect(names()).toEqual(['house']);
    expect(maps.load('half')).toMatchObject({ ok: false });
  });
});

describe('loading', () => {
  it('starts at Home and does not change the map', async () => {
    await save('house');
    await restartRos();
    expect(loaded()).toEqual({ name: null, mode: 'mapping' });
    expect(maps.load('house')).toEqual({ ok: true });
    expect(state.get().map.task).toBe('loading');
    await wait(1000);
    expect(loaded()).toEqual({ name: 'house', mode: 'using' });
    feed.watch('phone', true);
    await wait(1500);
    const before = feed.map;
    expect(before).not.toBeNull();
    await move(0.3, 0, 3000);
    expect(feed.map).toBe(before);
  });

  it('knows where the robot is after the user has said so', async () => {
    await save('house');
    await move(0.5, 0, 4000);
    await restartRos();
    maps.load('house');
    await wait(1000);
    expect(state.get().position?.x).toBeCloseTo(0, 1); // Wrong
    expect(maps.setPosition({ x: 2.1, y: 0.1, heading: 0.1 })).toEqual({
      ok: true,
    });
    await wait(1000);
    expect(state.get().position?.x).toBeCloseTo(2, 1);
    expect(state.get().position?.y).toBeCloseTo(0, 1);
    expect(loaded()).toEqual({ name: 'house', mode: 'using' });
  });

  it('stays where it is when switching to the map that it just made', async () => {
    await move(0.5, 0, 4000);
    await save('house');
    const { position } = state.get();
    maps.load('house');
    await wait(1000);
    expect(state.get().position?.x).toBeCloseTo(position?.x ?? NaN, 1);
    expect(loaded()?.mode).toBe('using');
  });

  it('does not claim a map that it may not have', async () => {
    await save('house');
    await move(0.5, 0, 6000);
    await restartRos();
    await move(0.5, 0, 3000);
    robot.control({ failLoad: true });
    maps.load('house');
    await wait(12_000);
    expect(result()).toMatchObject({ ok: false });
    expect(loaded()?.name).toBeNull();
  });

  it('fails without a lidar', async () => {
    await save('house');
    robot.control({ lidarSilent: true });
    maps.load('house');
    await wait(12_000);
    expect(result()).toMatchObject({ ok: false });
    expect(loaded()?.name).toBeNull();
  });

  it('ends the trip, and refuses a new one until it is done', async () => {
    await save('house');
    const go = () =>
      navigation.go({
        type: 'navigate',
        goal: { x: 3, y: 0, heading: 0 },
        stateTime: state.get().time,
      });
    expect(go()).toEqual({ ok: true });
    await wait(1000);
    maps.load('house');
    await wait(100);
    expect(state.get().navigation?.status).toBe('cancelled');
    expect(go()).toMatchObject({ ok: false });
    await wait(1000);
    expect(go()).toEqual({ ok: true });
  });

  it('is refused while somebody drives', async () => {
    await save('house');
    drive.drive('phone', {
      type: 'drive',
      linear: 0.1,
      angular: 0,
      stateTime: state.get().time,
    });
    expect(maps.load('house')).toMatchObject({ ok: false });
    expect(maps.newMap()).toMatchObject({ ok: false });
  });
});

it('adds to a loaded map', async () => {
  await save('house');
  maps.load('house');
  await wait(1000);
  await move(0.3, 0, 3000);
  const { position } = state.get();
  expect(maps.continueMapping()).toEqual({ ok: true });
  await wait(1000);
  expect(loaded()).toEqual({ name: 'house', mode: 'mapping' });
  expect(state.get().position?.x).toBeCloseTo(position?.x ?? NaN, 1);
  expect(maps.save('house', true)).toEqual({ ok: true });
});

it('a new map has its Home where it was begun', async () => {
  await save('house');
  await move(0.5, 0, 4000);
  expect(maps.newMap()).toEqual({ ok: true });
  await wait(2000);
  expect(loaded()).toEqual({ name: null, mode: 'mapping' });
  await move(0.5, 0, 1000);
  await save('second');
  expect(files.readWaypoints('second').Home?.x).toBeCloseTo(2, 1);
});

it('does one thing at a time', async () => {
  maps.save('house', false);
  expect(maps.newMap()).toMatchObject({ ok: false });
  expect(maps.delete('house')).toMatchObject({ ok: false });
  await wait(1000);
  expect(names()).toEqual(['house']);
});

it('deletes a map that is not in use', async () => {
  await save('house');
  expect(maps.delete('house')).toMatchObject({ ok: false });
  maps.newMap();
  await wait(2000);
  expect(maps.delete('house')).toEqual({ ok: true });
  expect(names()).toEqual([]);
});

it('still knows the map after the server has restarted, but not after ROS has', async () => {
  await save('house');
  maps.close();
  createControl();
  await wait(4000);
  expect(loaded()).toEqual({ name: 'house', mode: 'mapping' });
  robot.control({ ros: false });
  expect(loaded()).toBeNull();
  robot.control({ ros: true });
  await wait(1000);
  expect(loaded()?.name).toBeNull();
});

it('fails when ROS stops in the middle', async () => {
  await save('house');
  maps.load('house');
  robot.control({ ros: false });
  await wait(12_000);
  expect(state.get().map).toMatchObject({
    loaded: null,
    task: null,
    result: { ok: false },
  });
});

it.each(['', '.hidden', '../house', 'a/b', '-rf', 'a b', 'a'.repeat(51)])(
  'the name %j is not allowed',
  (name) => {
    expect(commandSchema.safeParse({ type: 'loadMap', name }).success).toBe(
      false,
    );
  },
);
