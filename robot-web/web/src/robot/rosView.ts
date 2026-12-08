import type { RobotState, Ros } from '@robot-web/shared';

export type Tone = 'ok' | 'warning' | 'danger' | 'unknown';

export interface RosView {
  /** For the status strip. */
  label: string;
  tone: Tone;
  text: string;
  canStart: boolean;
  canStop: boolean;
}

const views: Record<
  NonNullable<Ros['status']>,
  Omit<RosView, 'canStart' | 'canStop'> & Partial<RosView>
> = {
  stopped: {
    label: 'ROS not running',
    tone: 'unknown',
    text: 'ROS is not running',
    canStart: true,
  },
  starting: {
    label: 'ROS starting',
    tone: 'warning',
    text: 'ROS is starting. This takes about 20 seconds',
    canStop: true,
  },
  running: {
    label: 'ROS running',
    tone: 'ok',
    text: 'ROS is running',
    canStop: true,
  },
  notResponding: {
    label: 'ROS not responding',
    tone: 'danger',
    text: 'ROS was started, but the robot is not responding. Stop ROS and start it again',
    canStop: true,
  },
  stopping: {
    label: 'ROS stopping',
    tone: 'warning',
    text: 'ROS is stopping',
  },
  failed: {
    label: 'ROS failed',
    tone: 'danger',
    text: 'ROS ended with an error. Diagnostics shows its log',
    canStart: true,
  },
  external: {
    label: 'ROS running',
    tone: 'ok',
    text: 'ROS is running, but was not started as a service. To stop it, run ros_kill.sh on the robot',
  },
};

/** Decides what the page says about ROS, and whether it can be started or stopped. */
export function rosView({
  ros,
  rosConnected,
}: Pick<RobotState, 'ros' | 'rosConnected'>): RosView {
  const no = { canStart: false, canStop: false };
  if (ros.status !== null) {
    return { ...no, ...views[ros.status] };
  }
  return {
    ...no,
    label: rosConnected ? 'ROS running' : 'ROS not running',
    tone: rosConnected ? 'ok' : 'unknown',
    text: `ROS is ${rosConnected ? '' : 'not '}running. It can't be started or stopped here, because its service is not available`,
  };
}
