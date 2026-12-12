import type { CommandReply } from '@robot-web/shared';
import type { RobotAdapter } from './RobotAdapter.ts';
import type { StateStore } from './StateStore.ts';
import type { StopFile } from './StopFile.ts';

/** How long Resume waits for Nav2 before releasing the robot anyway. */
const CANCEL_TIMEOUT_MS = 2000;
const REPEAT_INTERVAL_MS = 1000;

const message = (error: unknown) =>
  error instanceof Error ? error.message : String(error);

export class EmergencyStop {
  readonly #robot: RobotAdapter;
  readonly #state: StateStore;
  readonly #file: StopFile;
  readonly #repeatTimer: NodeJS.Timeout;
  /** Counts stops, so that a Resume in progress can tell that there has been a newer one. */
  #stopCount = 0;
  /** As we last saw or left it. A difference means that another program changed it. */
  #fileExisted: boolean;

  constructor(robot: RobotAdapter, state: StateStore, file: StopFile) {
    this.#robot = robot;
    this.#state = state;
    this.#file = file;
    this.#fileExisted = file.exists();
    state.setStopRequested(this.#fileExisted);
    this.#repeatTimer = setInterval(() => this.#repeat(), REPEAT_INTERVAL_MS);
  }

  async stop(): Promise<CommandReply> {
    this.#stopCount += 1;
    this.#state.setStopRequested(true);
    // Stop the robot first. Nothing may delay this.
    const stopped = this.#send();

    let saveError: string | undefined;
    try {
      this.#file.save();
      this.#fileExisted = true;
    } catch (error) {
      saveError = message(error);
      console.error(`Unable to save the stop request: ${saveError}`);
    }

    const sendError = await stopped;
    // With ROS down nothing can move the robot, and propeller_node reads the file when it starts.
    if (sendError !== undefined && this.#state.get().rosConnected) {
      return { ok: false, reason: `The robot did not stop: ${sendError}` };
    }
    if (saveError !== undefined) {
      return {
        ok: true,
        warning: `The stop could not be saved, so a restart may release it: ${saveError}`,
      };
    }
    return { ok: true };
  }

  async resume(): Promise<CommandReply> {
    const stopCount = this.#stopCount;
    try {
      this.#file.remove();
      this.#fileExisted = false;
    } catch (error) {
      return {
        ok: false,
        reason: `The saved stop could not be removed: ${message(error)}`,
      };
    }
    this.#state.setStopRequested(false);
    if (!this.#state.get().rosConnected) {
      return { ok: true };
    }

    // A goal may have been set while the robot was stopped, so cancel again before releasing.
    await this.#cancelNavigation();
    this.#followFile();
    if (stopCount !== this.#stopCount) {
      return { ok: false, reason: 'STOP was pressed again' };
    }
    try {
      await this.#robot.setEmergencyStop(false);
    } catch (error) {
      return {
        ok: false,
        reason: `The robot did not resume: ${message(error)}`,
      };
    }
    return { ok: true };
  }

  close(): void {
    clearInterval(this.#repeatTimer);
  }

  /** Only ever repeats a stop, never a release. */
  #repeat(): void {
    this.#followFile();
    const { rosConnected, stop } = this.#state.get();
    if (rosConnected && stop.requested && stop.confirmed !== true) {
      void this.#send();
    }
  }

  /**
   * Others may create or remove the same file: a person, a script, or another program.
   * A file that we failed to save was never there, so it can't look like a Resume.
   */
  #followFile(): void {
    const exists = this.#file.exists();
    if (exists === this.#fileExisted) {
      return;
    }
    this.#fileExisted = exists;
    this.#state.setStopRequested(exists);
    if (exists) {
      this.#stopCount += 1;
      void this.#send();
    }
    // If it has gone, whoever removed it releases the robot. We only stop asking for a stop.
  }

  /** Returns the reason if the robot did not accept the stop. */
  async #send(): Promise<string | undefined> {
    const stopped = this.#robot.setEmergencyStop(true);
    void this.#cancelNavigation();
    try {
      await stopped;
      return undefined;
    } catch (error) {
      return message(error);
    }
  }

  async #cancelNavigation(): Promise<void> {
    let timer: NodeJS.Timeout | undefined;
    const timeout = new Promise<void>((resolve) => {
      timer = setTimeout(resolve, CANCEL_TIMEOUT_MS);
    });
    const cancelled = this.#robot
      .cancelNavigation()
      .catch((error: unknown) =>
        console.error(`Unable to cancel navigation: ${message(error)}`),
      );
    await Promise.race([cancelled, timeout]);
    clearTimeout(timer);
  }
}
