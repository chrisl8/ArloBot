import type { RobotState } from '@robot-web/shared';
import { describe, expect, it } from 'vitest';
import { driveView } from './driveView';
import { toPosition, toSpeed } from './joystick';

const max = { linear: 0.5, angular: 1 };

describe('joystick', () => {
  it('goes forward when pushed up, and turns left when pushed left', () => {
    expect(toSpeed(toPosition(0, -100, 100), max).linear).toBeCloseTo(0.5);
    expect(toSpeed(toPosition(-100, 0, 100), max).angular).toBeCloseTo(1);
  });

  it('never goes over the maximum, however far it is pulled', () => {
    expect(toSpeed(toPosition(0, 900, 100), max).linear).toBeCloseTo(-0.5);
  });

  it('does nothing near the middle, and starts gently', () => {
    expect(toSpeed(toPosition(5, 5, 100), max)).toEqual({
      linear: 0,
      angular: 0,
    });
    expect(toSpeed(toPosition(0, -13, 100), max).linear).toBeLessThan(0.01);
  });
});

describe('driveView', () => {
  const state: RobotState = {
    time: 0,
    simulated: true,
    rosConnected: true,
    ros: { status: 'running', log: [] },
    stop: { requested: false, confirmed: false },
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
  };

  it('only allows driving when the robot says that it is not stopped', () => {
    expect(driveView(true, state).canDrive).toBe(true);
    expect(driveView(false, state).canDrive).toBe(false);
    expect(driveView(true, null).canDrive).toBe(false);
    for (const change of [
      { rosConnected: false },
      { stop: { requested: true, confirmed: false } },
      { stop: { requested: false, confirmed: true } },
      { stop: { requested: false, confirmed: null } },
    ]) {
      const view = driveView(true, { ...state, ...change });
      expect(view.canDrive).toBe(false);
      expect(view.reasons).toHaveLength(1);
    }
  });
});
