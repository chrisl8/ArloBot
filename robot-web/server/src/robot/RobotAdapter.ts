import type { EventEmitter } from 'node:events';
import type {
  ArloStatus,
  GridMap,
  LidarScan,
  Pose,
  Speed,
} from '@robot-web/shared';

export interface RobotEvents {
  connection: [connected: boolean];
  status: [status: ArloStatus];
  speed: [speed: Speed];
  /** The robot repeats this every second while it is running. */
  stopActive: [active: boolean];
  /** Where the robot is on the map. Never sent if it is only a repeat of an old position. */
  position: [position: Pose];
  /** These two only come while the map is being watched. */
  map: [map: GridMap];
  scan: [scan: LidarScan];
}

/** The only way the rest of the server talks to a robot, real or simulated. */
export interface RobotAdapter extends EventEmitter<RobotEvents> {
  readonly simulated: boolean;
  start(): void;
  close(): void;
  /**
   * Latch or release the emergency stop.
   * Rejects if the robot refuses or does not answer. It must never hang.
   * Calls must reach the robot in the order they were made.
   */
  setEmergencyStop(active: boolean): Promise<void>;
  /** Must be repeated, because the robot soon stops without new commands. */
  drive(linear: number, angular: number): void;
  /** Cancel every navigation goal. Rejects if there is no answer, and may be slow to. */
  cancelNavigation(): Promise<void>;
  /** Somebody is looking at the map, or nobody is any more. */
  watchMap(watching: boolean): void;
}
