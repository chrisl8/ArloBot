import {
  isNavigating,
  type GridMap,
  type NavigationState,
  type RobotState,
} from '@robot-web/shared';
import { driveView } from './driveView.ts';

export interface MapView {
  /** The server has the same rules, and has the last word. */
  canGo: boolean;
  /** What is missing, or why the robot won't go. */
  messages: string[];
}

/** Decides whether the robot can be sent somewhere, and explains why not. */
export function mapView(
  connected: boolean,
  state: RobotState | null,
  map: GridMap | null,
): MapView {
  const { canDrive, reasons } = driveView(connected, state);
  const messages = [...reasons];
  if (state?.rosConnected) {
    if (!map) {
      messages.push('Waiting for the map');
    }
    if (!state.position) {
      messages.push("The robot doesn't know where it is");
    }
  }
  return {
    canGo:
      canDrive && !!map && !!state?.position && !isNavigating(state.navigation),
    messages,
  };
}

export function navigationText({
  goal,
  status,
  distance,
  reason,
}: NavigationState): string {
  switch (status) {
    case 'starting':
      return 'Finding the way';
    case 'going':
      if (!goal) return 'Going to a place that was not set here';
      return distance === null
        ? 'On the way'
        : `On the way, ${distance.toFixed(1)} m left`;
    case 'cancelling':
      return 'Cancelling';
    case 'arrived':
      return 'The robot has arrived';
    case 'cancelled':
      return 'The trip was cancelled';
    case 'failed':
      return `The robot did not get there: ${reason ?? 'unknown reason'}`;
  }
}
