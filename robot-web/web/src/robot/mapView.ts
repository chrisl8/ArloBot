import {
  isNavigating,
  isReplacingMap,
  type GridMap,
  type MapWaypoints,
  type NavigationState,
  type RobotState,
} from '@robot-web/shared';
import { driveView } from './driveView.ts';
import { NO_LIDAR_TEXT } from './rosView.ts';

/** Why the robot has no position, which is mostly when the lidar is missing. */
export const noPositionText = (state: RobotState): string =>
  state.lidar === false ? NO_LIDAR_TEXT : "The robot doesn't know where it is";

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
  const replacing = !!state && isReplacingMap(state.map);
  if (state?.rosConnected && !replacing) {
    if (!map) {
      messages.push('Waiting for the map');
    }
    if (!state.position) {
      messages.push(noPositionText(state));
    }
  }
  return {
    canGo:
      canDrive &&
      !replacing &&
      !!map &&
      !!state?.position &&
      !isNavigating(state.navigation),
    messages,
  };
}

/** The waypoints, if they belong to the map that the robot has now. */
export const currentWaypoints = (
  state: RobotState | null,
  waypoints: MapWaypoints | null,
): MapWaypoints | null =>
  state &&
  waypoints &&
  !isReplacingMap(state.map) &&
  state.map.loaded?.name === waypoints.map
    ? waypoints
    : null;

const taskTexts = {
  saving: 'Saving the map',
  loading: 'Loading the map',
  positioning: 'Finding the position on the map',
  clearing: 'Starting a new map',
};

export function mapStatusText({ rosConnected, map }: RobotState): string {
  const { loaded, task } = map;
  if (task) return taskTexts[task];
  if (!rosConnected) return 'No map without ROS';
  if (!loaded) return 'slam_toolbox is not answering';
  if (loaded.mode === 'using') {
    return loaded.name === null
      ? 'Unknown map. Load one again'
      : `Using ${loaded.name}`;
  }
  return loaded.name === null
    ? 'This map is not saved'
    : `Adding to ${loaded.name}. Save it to keep the changes`;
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
