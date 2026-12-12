import type { GridMap, MapStatus, RobotState } from '@robot-web/shared';
import { expect, it } from 'vitest';
import {
  currentWaypoints,
  mapStatusText,
  mapView,
  navigationText,
} from './mapView';

const state: RobotState = {
  time: 0,
  simulated: true,
  rosConnected: true,
  ros: { status: 'running', log: [] },
  stop: { requested: false, confirmed: false },
  status: null,
  speed: null,
  position: { x: 0, y: 0, heading: 0 },
  lidar: true,
  navigation: null,
  map: { loaded: null, task: null, result: null },
  idle: { minutes: 15, pausedUntil: null, stopsAt: null, lastStop: null },
  job: null,
  lastJob: null,
  goHome: { on: false, minutes: 5, startsAt: null },
};
const map: GridMap = {
  width: 1,
  height: 1,
  resolution: 1,
  x: 0,
  y: 0,
  cells: new Uint8Array(1),
};
const going = {
  goal: null,
  status: 'going',
  distance: null,
  reason: null,
} as const;

it('only allows Go when the robot can move and knows where it is', () => {
  expect(mapView(true, state, map).canGo).toBe(true);
  expect(mapView(false, null, null).canGo).toBe(false);
  expect(mapView(true, state, null).canGo).toBe(false);
  expect(mapView(true, { ...state, position: null }, map).canGo).toBe(false);
  expect(mapView(true, { ...state, navigation: going }, map).canGo).toBe(false);
  for (const confirmed of [true, null]) {
    const stop = { requested: false, confirmed };
    expect(mapView(true, { ...state, stop }, map).canGo).toBe(false);
  }
});

it('allows Go after a trip has ended', () => {
  const navigation = { ...going, status: 'cancelled' } as const;
  expect(mapView(true, { ...state, navigation }, map).canGo).toBe(true);
});

it('does not allow Go while the map is being replaced', () => {
  const during = (task: MapStatus['task']) =>
    mapView(true, { ...state, map: { ...state.map, task } }, map).canGo;
  expect(during('saving')).toBe(true);
  expect(during('loading')).toBe(false);
  expect(during('positioning')).toBe(false);
  expect(during('clearing')).toBe(false);
});

it('says which map this is, and whether it is saved', () => {
  const text = (loaded: MapStatus['loaded'], changes = {}) =>
    mapStatusText({ ...state, map: { ...state.map, loaded }, ...changes });
  expect(text({ name: null, mode: 'mapping' })).toContain('not saved');
  expect(text({ name: 'house', mode: 'mapping' })).toContain('Adding to house');
  expect(text({ name: 'house', mode: 'using' })).toBe('Using house');
  expect(text({ name: null, mode: 'using' })).toContain('Unknown map');
  expect(text(null)).toContain('not answering');
  expect(text(null, { rosConnected: false })).toContain('without ROS');
});

it('never shows the waypoints of another map', () => {
  const waypoints = { map: 'house', places: [] };
  const during = (name: string | null, task: MapStatus['task'] = null) =>
    currentWaypoints(
      {
        ...state,
        map: { loaded: { name, mode: 'using' }, task, result: null },
      },
      waypoints,
    );
  expect(during('house')).toBe(waypoints);
  expect(during('house', 'saving')).toBe(waypoints);
  expect(during('house', 'loading')).toBeNull();
  expect(during('garage')).toBeNull();
  expect(during(null)).toBeNull();
  expect(currentWaypoints(null, waypoints)).toBeNull();
});

it('only blames ROS when it is not running', () => {
  const stopped: RobotState = {
    ...state,
    rosConnected: false,
    ros: { status: 'stopped', log: [] },
    position: null,
  };
  expect(mapView(true, stopped, null).messages).toEqual(['ROS is not running']);
});

it('blames a missing lidar for a missing position', () => {
  const lost = { ...state, position: null };
  expect(mapView(true, lost, map).messages).toContain(
    "The robot doesn't know where it is",
  );
  expect(mapView(true, { ...lost, lidar: false }, map).messages).toContainEqual(
    expect.stringContaining('The lidar is not running'),
  );
});

it('says how far it is and why it failed', () => {
  const goal = { x: 0, y: 0, heading: 0 };
  expect(navigationText({ ...going, goal, distance: 2.345 })).toContain(
    '2.3 m',
  );
  expect(
    navigationText({ ...going, status: 'failed', reason: 'no way' }),
  ).toContain('no way');
});
