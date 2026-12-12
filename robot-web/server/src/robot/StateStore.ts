import { EventEmitter } from 'node:events';
import type {
  ArloStatus,
  GoHome,
  IdleTimeoutState,
  Job,
  JobResult,
  MapStatus,
  NavigationState,
  Pose,
  RobotState,
  Ros,
  Speed,
} from '@robot-web/shared';
import { FreshValue } from './FreshValue.ts';
import type { RobotAdapter } from './RobotAdapter.ts';

/** Status, speed and position arrive about ten times a second. */
const DATA_TIMEOUT_MS = 2000;
/** The stop state arrives once a second. */
const STOP_TIMEOUT_MS = 4000;

/**
 * The latest state of the robot.
 * Old values must never outlive the robot's reports, above all the stop state.
 */
export class StateStore extends EventEmitter<{ change: [] }> {
  #rosConnected = false;
  #lidar: boolean | null = null;
  #stopRequested = false;
  #navigation: NavigationState | null = null;
  #map: MapStatus = { loaded: null, task: null, result: null };
  #ros: Ros = { status: null, log: [] };
  #idle: IdleTimeoutState = {
    minutes: 0,
    pausedUntil: null,
    stopsAt: null,
    lastStop: null,
  };
  #job: Job | null = null;
  #lastJob: JobResult | null = null;
  #goHome: GoHome = { on: false, minutes: 5, startsAt: null };
  readonly #simulated: boolean;
  readonly #changed = () => this.emit('change');
  readonly #status = new FreshValue<ArloStatus>(DATA_TIMEOUT_MS, this.#changed);
  readonly #speed = new FreshValue<Speed>(DATA_TIMEOUT_MS, this.#changed);
  readonly #position = new FreshValue<Pose>(DATA_TIMEOUT_MS, this.#changed);
  readonly #stopConfirmed = new FreshValue<boolean>(
    STOP_TIMEOUT_MS,
    this.#changed,
  );

  constructor(robot: RobotAdapter) {
    super();
    this.#simulated = robot.simulated;
    robot.on('status', (status) => this.#status.set(status));
    robot.on('speed', (speed) => this.#speed.set(speed));
    robot.on('position', (position) => this.#position.set(position));
    robot.on('stopActive', (active) => this.#stopConfirmed.set(active));
    robot.on('lidar', (running) => {
      if (running !== this.#lidar) {
        this.#lidar = running;
        this.#changed();
      }
    });
    robot.on('connection', (connected) => {
      this.#rosConnected = connected;
      if (!connected) {
        this.#clear();
      }
      this.#changed();
    });
  }

  setStopRequested(requested: boolean): void {
    this.#stopRequested = requested;
    this.#changed();
  }

  setRos(ros: Ros): void {
    this.#ros = ros;
    this.#changed();
  }

  setNavigation(navigation: NavigationState | null): void {
    this.#navigation = navigation;
    this.#changed();
  }

  setMapStatus(map: MapStatus): void {
    this.#map = map;
    this.#changed();
  }

  setIdle(idle: IdleTimeoutState): void {
    this.#idle = idle;
    this.#changed();
  }

  setJob(job: Job | null, lastJob: JobResult | null, goHome: GoHome): void {
    this.#job = job;
    this.#lastJob = lastJob;
    this.#goHome = goHome;
    this.#changed();
  }

  /** Only move a robot that says it is not stopped. */
  canMove(): boolean {
    return (
      this.#rosConnected &&
      !this.#stopRequested &&
      this.#stopConfirmed.value === false
    );
  }

  get(): RobotState {
    return {
      time: performance.now(), // Unlike the date, this never jumps
      simulated: this.#simulated,
      rosConnected: this.#rosConnected,
      ros: this.#ros,
      stop: {
        requested: this.#stopRequested,
        confirmed: this.#stopConfirmed.value,
      },
      status: this.#status.value,
      speed: this.#speed.value,
      position: this.#position.value,
      lidar: this.#rosConnected ? this.#lidar : null,
      navigation: this.#navigation,
      map: this.#map,
      idle: this.#idle,
      job: this.#job,
      lastJob: this.#lastJob,
      goHome: this.#goHome,
    };
  }

  close(): void {
    this.removeAllListeners();
    this.#clear();
  }

  #clear(): void {
    this.#status.clear();
    this.#speed.clear();
    this.#position.clear();
    this.#stopConfirmed.clear();
    this.#lidar = null;
  }
}
