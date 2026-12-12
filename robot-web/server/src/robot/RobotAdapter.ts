import type { EventEmitter } from 'node:events';
import type {
  ArloStatus,
  GridMap,
  IgnoredSensors,
  LidarScan,
  Path,
  Pose,
  SensorReadings,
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
  /** Whether the lidar is running. Only sent while connected, at least when it changes. */
  lidar: [running: boolean];
  /** Somebody or something asked for a speed: /cmd_vel, whichever source it came from. */
  commanded: [];
  /** Nav2 has a goal, or no longer has one. */
  navigating: [active: boolean];
  /** The rest only comes while the map is being watched. */
  map: [map: GridMap];
  scan: [scan: LidarScan];
  path: [path: Path];
  /** Only while the sensors are being watched. */
  sensors: [readings: SensorReadings];
}

export interface LoadedMap {
  /** Null if it was never saved, or if we can't be sure. */
  name: string | null;
  mode: 'mapping' | 'using';
  /** Where the robot was when the map was begun. */
  start: Pose;
}

export interface NavigationResult {
  status: 'arrived' | 'cancelled' | 'failed';
  reason?: string;
}

export interface NavigationProgress {
  accepted(): void;
  /** What is left, in metres. */
  distance(distance: number): void;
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
  /**
   * Go to a place on the map, and wait for the result.
   * Rejects if the goal is refused or not answered soon.
   * Should an unanswered goal still be accepted, it must be cancelled.
   */
  navigate(goal: Pose, progress: NavigationProgress): Promise<NavigationResult>;
  /** Cancel every navigation goal. Rejects if there is no answer, and may be slow to. */
  cancelNavigation(): Promise<void>;
  /**
   * slam_toolbox doesn't know which map it has, so we keep a note there.
   * It survives a restart of this server, and disappears with slam_toolbox.
   */
  getLoadedMap(): Promise<LoadedMap>;
  setLoadedMap(map: LoadedMap): Promise<void>;
  /** The file has no extension. Can resolve although nothing was written. */
  saveMap(file: string): Promise<void>;
  /** Can resolve although nothing was loaded. Also forgets the obstacles that Nav2 knew. */
  loadMap(file: string, mode: LoadedMap['mode'], position: Pose): Promise<void>;
  /** Start again with an empty map. Also forgets the obstacles that Nav2 knew. */
  newMap(): Promise<void>;
  /** Somebody is looking at the map, or nobody is any more. */
  watchMap(watching: boolean): void;
  /** Somebody is looking at the sensors, or nobody is any more. */
  watchSensors(watching: boolean): void;
  /** The sensor groups that ROS tells the board to ignore. Rejects if ROS doesn't answer. */
  getIgnoredSensors(): Promise<IgnoredSensors>;
  /** Ask for an LED to be switched. The new state arrives with the readings. */
  setLed(led: number, on: boolean): Promise<void>;
}
