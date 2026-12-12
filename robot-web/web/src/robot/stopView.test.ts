import type { RobotState } from '@robot-web/shared';
import { expect, it } from 'vitest';
import { stopView, type StopInput } from './stopView.ts';

const view = (
  stop: RobotState['stop'],
  { rosConnected = true, ...input }: Partial<StopInput & RobotState> = {},
) =>
  stopView({
    connected: true,
    pending: null,
    state: {
      time: 0,
      simulated: true,
      rosConnected,
      ros: { status: null, log: [] }, // STOP must not depend on it
      stop,
      status: null,
      speed: null,
      position: null,
      lidar: null,
      navigation: null,
      map: { loaded: null, task: null, result: null },
      idle: { minutes: 15, pausedUntil: null, stopsAt: null, lastStop: null },
      job: null,
      lastJob: null,
      goHome: { on: false, minutes: 5, startsAt: null },
    },
    ...input,
  });

it('offers only STOP while the robot is free to move', () => {
  expect(view({ requested: false, confirmed: false })).toEqual({
    canStop: true,
    canResume: false,
    tone: 'normal',
    message: null,
  });
});

it('offers Resume once the robot confirms, whoever asked for the stop', () => {
  for (const requested of [true, false]) {
    expect(view({ requested, confirmed: true }).canResume).toBe(true);
  }
});

it('does not offer Resume for an unconfirmed stop', () => {
  for (const confirmed of [false, null]) {
    expect(view({ requested: true, confirmed })).toMatchObject({
      canStop: true,
      canResume: false,
      message: 'Stop not confirmed',
    });
  }
});

it('offers Resume for a requested stop when ROS is not running', () => {
  expect(
    view({ requested: true, confirmed: null }, { rosConnected: false }),
  ).toMatchObject({ canStop: true, canResume: true });
});

it('warns if the robot is not answering', () => {
  expect(view({ requested: false, confirmed: null })).toMatchObject({
    canStop: true,
    tone: 'warning',
  });
});

it('still offers STOP while resuming', () => {
  expect(
    view({ requested: false, confirmed: true }, { pending: 'resume' }),
  ).toMatchObject({ canStop: true, canResume: false });
});

it('offers STOP before the first state arrives', () => {
  expect(
    stopView({ connected: true, state: null, pending: null }).canStop,
  ).toBe(true);
});

it('offers nothing without a connection', () => {
  expect(
    stopView({ connected: false, state: null, pending: null }),
  ).toMatchObject({
    canStop: false,
    canResume: false,
    message: "No connection, STOP won't work",
  });
});
