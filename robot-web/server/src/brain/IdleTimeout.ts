import {
  isNavigating,
  type CommandReply,
  type IdleTimeoutState,
} from '@robot-web/shared';
import type { RobotAdapter } from '../robot/RobotAdapter.ts';
import type { RosControl } from '../robot/RosControl.ts';
import type { StateStore } from '../robot/StateStore.ts';

const CHECK_MS = 1000;
/** A pause ends this long after the last command from any browser, as in the old server. */
export const PAUSE_MS = 2 * 60 * 60 * 1000;

/**
 * Stops ROS after some minutes without /cmd_vel, so that a robot left alone doesn't drain its batteries.
 * It never does that while a job or a trip goes on, nor while ROS is starting or stopping.
 */
export class IdleTimeout {
  readonly #state: StateStore;
  readonly #rosControl: Pick<RosControl, 'stop'>;
  readonly #robot: RobotAdapter;
  readonly #minutes: number;
  /** Whether a job is going on, also while it waits at a place. */
  #isBusy: () => boolean = () => false;
  #lastActivity = performance.now();
  #lastBrowserActivity = performance.now();
  #paused = false;
  #lastStop: number | null = null;
  #stopping: false | 'sending' | 'accepted' = false;
  #published = '';
  readonly #timer: NodeJS.Timeout;
  readonly #onCommanded = () => {
    this.#lastActivity = performance.now();
  };

  constructor(
    robot: RobotAdapter,
    state: StateStore,
    rosControl: Pick<RosControl, 'stop'>,
    minutes: number,
  ) {
    this.#robot = robot;
    this.#state = state;
    this.#rosControl = rosControl;
    this.#minutes = minutes;
    robot.on('commanded', this.#onCommanded);
    this.#timer = setInterval(() => this.#check(), CHECK_MS);
    this.#check();
  }

  /** Jobs are made after this, and use it. */
  set isBusy(isBusy: () => boolean) {
    this.#isBusy = isBusy;
  }

  /** Any command from a browser: somebody is still using the page. */
  browserActive(): void {
    this.#lastBrowserActivity = performance.now();
  }

  pause(paused: boolean): CommandReply {
    if (this.#minutes === 0) {
      return { ok: false, reason: 'The idle timeout is switched off' };
    }
    this.#paused = paused;
    this.#lastBrowserActivity = performance.now();
    // Starting again gives the whole time, rather than stopping ROS at once.
    this.#lastActivity = performance.now();
    console.log(
      paused ? 'Idle timeout paused.' : 'Idle timeout switched on again.',
    );
    this.#check();
    return { ok: true };
  }

  close(): void {
    clearInterval(this.#timer);
    this.#robot.off('commanded', this.#onCommanded);
  }

  #check(): void {
    const now = performance.now();
    const { ros, navigation } = this.#state.get();
    if (this.#stopping === 'accepted' && ros.status !== 'running') {
      this.#stopping = false; // Its stop has begun
    }
    if (
      ros.status !== 'running' ||
      this.#isBusy() ||
      isNavigating(navigation)
    ) {
      // The count starts again when ROS is running and nothing goes on.
      this.#lastActivity = now;
    }
    if (this.#paused && now - this.#lastBrowserActivity >= PAUSE_MS) {
      this.#paused = false;
      this.#lastActivity = now;
      console.log('Idle timeout switched on again after 2 hours.');
    }
    const counting =
      this.#minutes > 0 &&
      !this.#paused &&
      !this.#stopping &&
      ros.status === 'running';
    const stopsAt = counting
      ? this.#lastActivity + this.#minutes * 60_000
      : null;
    if (stopsAt !== null && now >= stopsAt) {
      void this.#stop();
    }
    this.#publish(stopsAt);
  }

  async #stop(): Promise<void> {
    this.#stopping = 'sending';
    this.#lastStop = performance.now();
    console.log(
      `Stopping ROS, because nobody has driven for ${this.#minutes} minutes.`,
    );
    const reply = await this.#rosControl.stop();
    if (reply.ok) {
      // The reply only says that it was accepted. ROS still shows as running for a moment.
      this.#stopping = 'accepted';
    } else {
      console.error(`The idle timeout could not stop ROS: ${reply.reason}`);
      this.#stopping = false;
    }
    this.#lastActivity = performance.now(); // If it failed, try again after the whole time
    this.#check();
  }

  #publish(stopsAt: number | null): void {
    const idle: IdleTimeoutState = {
      minutes: this.#minutes,
      pausedUntil: this.#paused ? this.#lastBrowserActivity + PAUSE_MS : null,
      stopsAt,
      lastStop: this.#lastStop,
    };
    // stopsAt moves with every speed command, so only report changes of a second or more.
    const key = JSON.stringify({
      ...idle,
      stopsAt: stopsAt === null ? null : Math.round(stopsAt / 1000),
      pausedUntil:
        idle.pausedUntil === null ? null : Math.round(idle.pausedUntil / 1000),
    });
    if (key !== this.#published) {
      this.#published = key;
      this.#state.setIdle(idle);
    }
  }
}
