import type { GridMap, RobotState } from '@robot-web/shared';
import { expect, it } from 'vitest';
import { mapView, navigationText } from './mapView';

const state: RobotState = {
  time: 0,
  simulated: true,
  rosConnected: true,
  ros: { status: 'running', log: [] },
  stop: { requested: false, confirmed: false },
  status: null,
  speed: null,
  position: { x: 0, y: 0, heading: 0 },
  navigation: null,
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

it('only blames ROS when it is not running', () => {
  const stopped: RobotState = {
    ...state,
    rosConnected: false,
    ros: { status: 'stopped', log: [] },
    position: null,
  };
  expect(mapView(true, stopped, null).messages).toEqual(['ROS is not running']);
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
