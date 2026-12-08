import type { Command, RobotState } from '@robot-web/shared';

export interface StopInput {
  connected: boolean;
  state: RobotState | null;
  /** The command that is waiting for its reply. */
  pending: Command['type'] | null;
}

export interface StopView {
  /** STOP is always offered while connected, whatever the state is. */
  canStop: boolean;
  canResume: boolean;
  tone: 'normal' | 'stopped' | 'warning' | 'danger';
  message: string | null;
}

/** Decides what the STOP controls show. */
export function stopView({ connected, state, pending }: StopInput): StopView {
  if (!connected) {
    return {
      canStop: false,
      canResume: false,
      tone: 'danger',
      message: "No connection, STOP won't work",
    };
  }
  const view = { canStop: true, canResume: false };
  if (!state) {
    return { ...view, tone: 'warning', message: 'Waiting for the robot' };
  }
  const { rosConnected, stop } = state;
  if (pending === 'resume') {
    return { ...view, tone: 'stopped', message: 'Resuming…' };
  }
  if (stop.confirmed === true) {
    return {
      ...view,
      canResume: true,
      tone: 'stopped',
      message: 'Robot is stopped',
    };
  }
  if (!rosConnected) {
    // Nothing can drive the robot without ROS, and it starts stopped if a stop was requested.
    return stop.requested
      ? {
          ...view,
          canResume: true,
          tone: 'stopped',
          message: 'ROS is not running. The robot will start stopped',
        }
      : { ...view, tone: 'normal', message: null };
  }
  if (stop.requested) {
    return pending === 'stop'
      ? { ...view, tone: 'warning', message: 'Stopping…' }
      : { ...view, tone: 'danger', message: 'Stop not confirmed' };
  }
  if (stop.confirmed === null) {
    return {
      ...view,
      tone: 'warning',
      message: 'The robot is not answering. STOP may not work',
    };
  }
  return { ...view, tone: 'normal', message: null };
}
