import {
  MAX_SPEED,
  type CommandReply,
  type DriveCommand,
} from '@robot-web/shared';
import type { RobotAdapter } from './RobotAdapter.ts';
import type { StateStore } from './StateStore.ts';

/** Movement must be based on a state that the browser received this recently. */
const MAX_STATE_AGE_MS = 500;
/** The browser repeats its command every 100 ms while the joystick is held. */
const SILENCE_MS = 300;
/** After a longer gap than this, a joystick that is still held may not set the robot off again. */
const MAX_GAP_MS = 1000;

const limit = (value: number, max: number) =>
  Math.max(-max, Math.min(max, value));

const refuse = (reason: string): CommandReply => ({ ok: false, reason });

/**
 * Passes joystick commands to the robot, from one browser at a time.
 * The robot must never move because of an old command, or one that nobody is still giving.
 */
export class Drive {
  readonly #robot: RobotAdapter;
  readonly #state: StateStore;
  /**
   * Browsers whose joystick is held, and whether it may move the robot.
   * Once it may not, it has to be let go first.
   */
  readonly #held = new Map<string, boolean>();
  /** When each of those was touched, or last moved the robot. */
  readonly #lastMoved = new Map<string, number>();
  #driver: string | undefined;
  #silenceTimer: NodeJS.Timeout | undefined;

  constructor(robot: RobotAdapter, state: StateStore) {
    this.#robot = robot;
    this.#state = state;
    state.on('change', () => {
      if (!this.#ready()) {
        for (const browser of this.#held.keys()) {
          this.#held.set(browser, false);
        }
        this.#halt();
      }
    });
  }

  drive(browser: string, command: DriveCommand): CommandReply {
    const linear = limit(command.linear, MAX_SPEED.linear);
    const angular = limit(command.angular, MAX_SPEED.angular);
    if (linear === 0 && angular === 0) {
      this.letGo(browser);
      return { ok: true };
    }

    const { time } = this.#state.get();
    const lastMoved = this.#lastMoved.get(browser) ?? time;
    this.#lastMoved.set(browser, lastMoved);
    if (this.#held.has(browser) && time - lastMoved > MAX_GAP_MS) {
      this.#held.set(browser, false);
    }

    const allowed =
      this.#held.get(browser) ??
      (this.#ready() &&
        (this.#driver === undefined || this.#driver === browser));
    this.#held.set(browser, allowed);
    if (!allowed) {
      if (!this.#ready()) {
        return refuse('The robot is stopped or not answering');
      }
      return refuse(
        this.#driver === undefined
          ? 'Let go of the joystick first'
          : 'Somebody else is driving',
      );
    }
    if (this.#driver !== undefined && this.#driver !== browser) {
      this.#held.set(browser, false);
      return refuse('Somebody else is driving');
    }

    const age = time - command.stateTime;
    if (age < 0 || age > MAX_STATE_AGE_MS) {
      // Not repeated, so the silence timer stops the robot if this goes on.
      return refuse('The connection is too slow to drive');
    }

    if (this.#driver === undefined) {
      this.#driver = browser;
      // Otherwise Nav2 would take over again as soon as the joystick is let go.
      this.#robot.cancelNavigation().catch((error: unknown) => {
        console.error('Unable to cancel navigation:', error);
      });
    }
    this.#lastMoved.set(browser, time);
    clearTimeout(this.#silenceTimer);
    this.#silenceTimer = setTimeout(() => this.#halt(), SILENCE_MS);
    this.#send(linear, angular);
    return { ok: true };
  }

  /** The joystick was let go, or the browser has gone. */
  letGo(browser: string): void {
    this.#held.delete(browser);
    this.#lastMoved.delete(browser);
    if (this.#driver === browser) {
      this.#halt();
    }
  }

  close(): void {
    this.#halt();
  }

  /** Only drive a robot that says it is not stopped. */
  #ready(): boolean {
    const { rosConnected, stop } = this.#state.get();
    return rosConnected && !stop.requested && stop.confirmed === false;
  }

  /** Sends a single zero. Repeating it would keep Nav2 from driving. */
  #halt(): void {
    clearTimeout(this.#silenceTimer);
    if (this.#driver !== undefined) {
      this.#driver = undefined;
      this.#send(0, 0);
    }
  }

  #send(linear: number, angular: number): void {
    try {
      this.#robot.drive(linear, angular);
    } catch (error) {
      // This can run in the middle of a STOP, which must carry on.
      console.error('Unable to send a drive command:', error);
    }
  }
}
