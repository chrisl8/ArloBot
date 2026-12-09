import {
  MAX_SPEED,
  type CommandReply,
  type DriveCommand,
} from '@robot-web/shared';
import type { Navigation } from './Navigation.ts';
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
  readonly #navigation: Navigation;
  /**
   * Browsers whose joystick is held, and whether it may move the robot.
   * Once it may not, it has to be let go first.
   */
  readonly #held = new Map<string, boolean>();
  /** When each of those was touched, or last moved the robot. */
  readonly #lastMoved = new Map<string, number>();
  #driver: string | undefined;
  #silenceTimer: NodeJS.Timeout | undefined;

  constructor(robot: RobotAdapter, state: StateStore, navigation: Navigation) {
    this.#robot = robot;
    this.#state = state;
    this.#navigation = navigation;
    state.on('change', () => {
      if (!this.#state.canMove()) {
        for (const browser of this.#held.keys()) {
          this.#held.set(browser, false);
        }
        this.#halt();
      }
    });
  }

  /** Somebody is driving now. */
  get active(): boolean {
    return this.#driver !== undefined;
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
      (this.#state.canMove() &&
        (this.#driver === undefined || this.#driver === browser));
    this.#held.set(browser, allowed);
    if (!allowed) {
      if (!this.#state.canMove()) {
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
      void this.#navigation.cancel();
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
