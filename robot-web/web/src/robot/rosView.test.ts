import { rosSchema, type Ros } from '@robot-web/shared';
import { expect, it } from 'vitest';
import { rosView } from './rosView.ts';

const view = (status: Ros['status'], rosConnected = false) =>
  rosView({ ros: { status, log: [] }, rosConnected });
const statuses = rosSchema.shape.status.unwrap().options;

it('offers Start only when ROS is not running', () => {
  expect(statuses.filter((status) => view(status).canStart)).toEqual([
    'stopped',
    'failed',
  ]);
});

it('offers Stop whenever the service is running, also to recover', () => {
  expect(statuses.filter((status) => view(status).canStop)).toEqual([
    'starting',
    'running',
    'notResponding',
  ]);
});

it('still says whether ROS is running without the service', () => {
  for (const connected of [true, false]) {
    expect(view(null, connected)).toMatchObject({
      label: connected ? 'ROS running' : 'ROS not running',
      canStart: false,
      canStop: false,
    });
  }
});

it('says that the lidar is missing while ROS otherwise runs', () => {
  const ros: Ros = { status: 'running', log: [] };
  expect(rosView({ ros, rosConnected: true, lidar: false })).toMatchObject({
    label: 'No lidar',
    tone: 'danger',
    canStop: true,
  });
  expect(rosView({ ros, rosConnected: true, lidar: null }).label).toBe(
    'ROS running',
  );
  // It is not the main problem then.
  expect(
    rosView({
      ros: { status: 'notResponding', log: [] },
      rosConnected: true,
      lidar: false,
    }).label,
  ).toBe('ROS not responding');
});
