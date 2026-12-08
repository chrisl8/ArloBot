import { EventEmitter } from 'node:events';
import type { ArloStatus, RobotState, Ros, Speed } from '@robot-web/shared';
import type { RobotAdapter } from './RobotAdapter.ts';

/** Status and speed arrive about ten times a second. */
const DATA_TIMEOUT_MS = 2000;
/** The stop state arrives once a second. */
const STOP_TIMEOUT_MS = 4000;

/** A value that goes back to null when it stops being updated. */
class FreshValue<T> {
  #value: T | null = null;
  #timer: NodeJS.Timeout | undefined;
  readonly #timeout: number;
  readonly #onChange: () => void;

  constructor(timeout: number, onChange: () => void) {
    this.#timeout = timeout;
    this.#onChange = onChange;
  }

  get value(): T | null {
    return this.#value;
  }

  set(value: T): void {
    clearTimeout(this.#timer);
    this.#timer = setTimeout(() => this.clear(), this.#timeout);
    this.#value = value;
    this.#onChange();
  }

  clear(): void {
    clearTimeout(this.#timer);
    this.#value = null;
    this.#onChange();
  }
}

/**
 * The latest state of the robot.
 * Old values must never outlive the robot's reports, above all the stop state.
 */
export class StateStore extends EventEmitter<{ change: [] }> {
  #rosConnected = false;
  #stopRequested = false;
  #ros: Ros = { status: null, log: [] };
  readonly #simulated: boolean;
  readonly #changed = () => this.emit('change');
  readonly #status = new FreshValue<ArloStatus>(DATA_TIMEOUT_MS, this.#changed);
  readonly #speed = new FreshValue<Speed>(DATA_TIMEOUT_MS, this.#changed);
  readonly #stopConfirmed = new FreshValue<boolean>(
    STOP_TIMEOUT_MS,
    this.#changed,
  );

  constructor(robot: RobotAdapter) {
    super();
    this.#simulated = robot.simulated;
    robot.on('status', (status) => this.#status.set(status));
    robot.on('speed', (speed) => this.#speed.set(speed));
    robot.on('stopActive', (active) => this.#stopConfirmed.set(active));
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
    };
  }

  close(): void {
    this.removeAllListeners();
    this.#clear();
  }

  #clear(): void {
    this.#status.clear();
    this.#speed.clear();
    this.#stopConfirmed.clear();
  }
}
