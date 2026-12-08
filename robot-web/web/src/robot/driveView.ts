import type { RobotState } from '@robot-web/shared';
import { rosView } from './rosView.ts';

export interface DriveView {
  /** The server has the same rule, and has the last word. */
  canDrive: boolean;
  /** Why the robot won't move, or not in every direction. */
  reasons: string[];
}

/** Decides whether the joystick works, and explains why the robot may not move. */
export function driveView(
  connected: boolean,
  state: RobotState | null,
): DriveView {
  const no = (reason: string) => ({ canDrive: false, reasons: [reason] });
  if (!connected) return no('No connection to the robot');
  if (!state) return no('Waiting for the robot');
  const { rosConnected, stop, status } = state;
  if (!rosConnected) return no(rosView(state).text);
  if (stop.requested || stop.confirmed === true) {
    return no('Press Resume to drive');
  }
  if (stop.confirmed === null) return no('The robot is not answering');

  const reasons: string[] = [];
  if (!status) {
    reasons.push('The robot is not reporting its sensors');
  } else {
    if (!status.left_motor_power || !status.right_motor_power) {
      reasons.push('Motor power is off');
    }
    if (status.cliff) reasons.push('Cliff detected');
    if (status.floor_obstacle) reasons.push('Obstacle on the floor');
    if (!status.safe_to_proceed)
      reasons.push("Blocked ahead, can't go forward");
    if (!status.safe_to_recede) reasons.push("Blocked behind, can't reverse");
    if (status.escaping) reasons.push('Moving away from an obstacle by itself');
  }
  return { canDrive: true, reasons };
}
