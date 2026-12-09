import type { GridMap, RobotState } from '@robot-web/shared';
import { rosView } from './rosView.ts';

/** Explains what is missing on the map, or returns null. */
export function mapMessage(
  connected: boolean,
  state: RobotState | null,
  map: GridMap | null,
): string | null {
  if (!connected) return 'No connection to the robot';
  if (!state) return 'Waiting for the robot';
  if (!state.rosConnected) return rosView(state).text;
  if (!map) return 'Waiting for the map';
  if (!state.position) return "The robot doesn't know where it is";
  return null;
}
