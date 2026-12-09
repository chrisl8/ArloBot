import { mkdirSync, mkdtempSync, rmSync, writeFileSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import type { MapStatus, Pose } from '@robot-web/shared';
import { afterEach, beforeEach, expect, it, vi } from 'vitest';
import { MapFiles } from './MapFiles.ts';
import { SimulatedRobot } from './SimulatedRobot.ts';
import { StateStore } from './StateStore.ts';
import { StopFile } from './StopFile.ts';
import { WaypointControl } from './WaypointControl.ts';

let folder: string;
let robot: SimulatedRobot;
let state: StateStore;
let files: MapFiles;
let control: WaypointControl;

const zero: Pose = { x: 0, y: 0, heading: 0 };
const there: Pose = { x: 1, y: 2, heading: 0.5 };
const names = () => control.waypoints?.places?.map(({ name }) => name);

const use = (name: string | null, task: MapStatus['task'] = null) =>
  state.setMapStatus({ loaded: { name, mode: 'using' }, task, result: null });

beforeEach(() => {
  folder = mkdtempSync(join(tmpdir(), 'robot-web-test-'));
  robot = new SimulatedRobot(new StopFile(folder));
  state = new StateStore(robot);
  files = new MapFiles(join(folder, 'maps'), join(folder, 'waypoints'));
  control = new WaypointControl(state, files);
  use('house');
});

afterEach(() => {
  vi.restoreAllMocks();
  control.close();
  robot.close();
  state.close();
  rmSync(folder, { recursive: true, force: true });
});

it('keeps the waypoints of each map, with Home first', () => {
  expect(control.save('house', 'Kitchen', there, false)).toEqual({ ok: true });
  expect(control.save('house', 'Bed', there, false)).toEqual({ ok: true });
  expect(names()).toEqual(['Home', 'Bed', 'Kitchen']);
  use('garage');
  expect(control.waypoints).toEqual({
    map: 'garage',
    places: [{ name: 'Home', position: zero }],
  });
  use('house');
  expect(names()).toEqual(['Home', 'Bed', 'Kitchen']);
});

it('only replaces a waypoint when asked to', () => {
  control.save('house', 'Kitchen', there, false);
  expect(control.save('house', 'Kitchen', zero, false)).toMatchObject({
    ok: false,
  });
  expect(files.readWaypoints('house').Kitchen).toEqual(there);
  expect(control.save('house', 'Kitchen', zero, true)).toEqual({ ok: true });
  expect(files.readWaypoints('house').Kitchen).toEqual(zero);
});

it('can move Home, but not delete it', () => {
  expect(control.save('house', 'Home', there, true)).toEqual({ ok: true });
  expect(control.delete('house', 'Home')).toMatchObject({ ok: false });
  expect(files.readWaypoints('house')).toEqual({ Home: there });
});

it('deletes the others', () => {
  control.save('house', 'Kitchen', there, false);
  expect(control.delete('house', 'Kitchen')).toEqual({ ok: true });
  expect(names()).toEqual(['Home']);
});

it('has none without a saved map', () => {
  use(null);
  expect(control.waypoints).toBeNull();
  expect(control.save('house', 'Kitchen', there, false)).toMatchObject({
    ok: false,
  });
});

it('changes nothing for another map, or while the map is being worked on', () => {
  expect(control.save('garage', 'Kitchen', there, false)).toMatchObject({
    ok: false,
  });
  use('house', 'saving');
  expect(control.save('house', 'Kitchen', there, false)).toMatchObject({
    ok: false,
  });
  expect(names()).toEqual(['Home']);
});

it('never writes over a file that it can not read', () => {
  vi.spyOn(console, 'error').mockImplementation(() => {});
  mkdirSync(join(folder, 'waypoints'));
  writeFileSync(join(folder, 'waypoints', 'garage.json'), '{ "Kitchen": ');
  use('garage');
  expect(control.waypoints).toEqual({ map: 'garage', places: null });
  expect(control.save('garage', 'Bed', there, true)).toEqual({
    ok: false,
    reason: "The waypoints of garage can't be read",
  });
});
