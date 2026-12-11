import { EventEmitter } from 'node:events';
import type {
  CommandReply,
  IgnoredSensors,
  SensorLayout,
  SensorReadings,
  SensorReport,
} from '@robot-web/shared';
import { FreshValue } from './FreshValue.ts';
import type { RobotAdapter } from './RobotAdapter.ts';
import { sensorLayout } from './sensorLayout.ts';

/** The board reports about 10 times a second. */
const READINGS_TIMEOUT_MS = 1000;
const MIN_SEND_INTERVAL_MS = 90;
const IGNORED_INTERVAL_MS = 2000;
const IGNORED_TIMEOUT_MS = 5000;

/**
 * Every reading from the Propeller board, for the browsers that show them.
 * They are only fetched while there are any.
 */
export class SensorFeed extends EventEmitter<{ report: [SensorReport] }> {
  readonly #robot: RobotAdapter;
  readonly #layout: SensorLayout;
  readonly #browsers = new Set<string>();
  readonly #readings = new FreshValue<SensorReadings>(READINGS_TIMEOUT_MS, () =>
    this.#send(),
  );

  readonly #ignored = new FreshValue<IgnoredSensors>(IGNORED_TIMEOUT_MS, () =>
    this.#send(),
  );

  readonly #presses: number[];
  #lastSent = -Infinity;
  #sendTimer: NodeJS.Timeout | undefined;
  #ignoredTimer: NodeJS.Timeout | undefined;

  constructor(robot: RobotAdapter, layout: SensorLayout = sensorLayout) {
    super();
    this.#robot = robot;
    this.#layout = layout;
    this.#presses = layout.buttons.map(() => 0);
    robot.on('sensors', (readings) => {
      if (this.#browsers.size === 0) {
        return;
      }
      // Each press is in one report only, and reports can be skipped below.
      readings.buttons.forEach((pressed, button) => {
        if (pressed) {
          this.#presses[button] = (this.#presses[button] ?? 0) + 1;
        }
      });
      this.#readings.set(readings);
    });
    robot.on('connection', (connected) => {
      if (!connected) {
        this.#readings.clear();
        this.#ignored.clear();
      }
    });
  }

  get report(): SensorReport {
    return {
      layout: this.#layout,
      readings: this.#readings.value,
      ignored: this.#ignored.value,
      presses: [...this.#presses],
    };
  }

  watch(browser: string, watching: boolean): void {
    const watched = this.#browsers.size > 0;
    if (watching) {
      this.#browsers.add(browser);
    } else {
      this.#browsers.delete(browser);
    }
    const watchedNow = this.#browsers.size > 0;
    if (watchedNow === watched) {
      return;
    }
    this.#robot.watchSensors(watchedNow);
    clearInterval(this.#ignoredTimer);
    if (watchedNow) {
      this.#fetchIgnored();
      this.#ignoredTimer = setInterval(
        () => this.#fetchIgnored(),
        IGNORED_INTERVAL_MS,
      );
    } else {
      // They would be old when somebody looks again.
      this.#readings.clear();
      this.#ignored.clear();
    }
  }

  /** Lights don't move the robot, so STOP doesn't matter here. */
  async setLed(led: number, on: boolean): Promise<CommandReply> {
    const info = this.#layout.leds[led];
    if (!info) {
      return { ok: false, reason: 'The robot has no such LED' };
    }
    if (info.setByBoard) {
      return { ok: false, reason: 'The board sets this LED itself' };
    }
    try {
      await this.#robot.setLed(led, on);
      return { ok: true };
    } catch (error) {
      return {
        ok: false,
        reason: `Unable to switch the LED: ${error instanceof Error ? error.message : String(error)}`,
      };
    }
  }

  close(): void {
    clearInterval(this.#ignoredTimer);
    clearTimeout(this.#sendTimer);
    this.removeAllListeners();
    this.#readings.clear();
    this.#ignored.clear();
  }

  #fetchIgnored(): void {
    this.#robot.getIgnoredSensors().then(
      (ignored) => {
        if (this.#browsers.size > 0) {
          this.#ignored.set(ignored);
        }
      },
      () => this.#ignored.clear(),
    );
  }

  /** At most every MIN_SEND_INTERVAL_MS, but the last change is never left out. */
  #send(): void {
    if (this.#sendTimer) {
      return;
    }
    const wait = this.#lastSent + MIN_SEND_INTERVAL_MS - performance.now();
    if (wait > 0) {
      this.#sendTimer = setTimeout(() => {
        this.#sendTimer = undefined;
        this.#send();
      }, wait);
      return;
    }
    this.#lastSent = performance.now();
    this.emit('report', this.report);
  }
}
