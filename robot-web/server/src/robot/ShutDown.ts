import { execFile } from 'node:child_process';
import { promisify } from 'node:util';
import type { CommandReply } from '@robot-web/shared';
import type { EmergencyStop } from './EmergencyStop.ts';

const TIMEOUT_MS = 5000;

/** The computer that runs the robot. */
export interface Computer {
  /** Resolves once the request is accepted. Rejects if it is refused. */
  powerOff(): Promise<void>;
}

/**
 * Needs a sudo rule for exactly this command, which setup-jazzy.sh adds.
 * Systemd then stops robot-base like any other service, so ROS stops cleanly.
 */
export class SystemdComputer implements Computer {
  async powerOff(): Promise<void> {
    try {
      await promisify(execFile)(
        'sudo',
        ['-n', '/usr/bin/systemctl', 'poweroff'],
        { timeout: TIMEOUT_MS },
      );
    } catch (error) {
      // sudo explains itself on stderr, e.g. "a password is required".
      const stderr = (error as { stderr?: unknown }).stderr;
      throw new Error(
        typeof stderr === 'string' && stderr.trim() !== ''
          ? stderr.trim()
          : error instanceof Error
            ? error.message
            : String(error),
        { cause: error },
      );
    }
  }
}

/** Never turns off the computer it runs on. */
export class SimulatedComputer implements Computer {
  poweredOff = false;

  powerOff(): Promise<void> {
    this.poweredOff = true;
    console.error('Simulated robot: the computer would shut down now');
    return Promise.resolve();
  }
}

const message = (error: unknown) =>
  error instanceof Error ? error.message : String(error);

/** Presses STOP, then turns the computer off, so that the power can be cut safely. */
export class ShutDown {
  readonly #computer: Computer;
  readonly #emergencyStop: EmergencyStop;

  constructor(computer: Computer, emergencyStop: EmergencyStop) {
    this.#computer = computer;
    this.#emergencyStop = emergencyStop;
  }

  async run(): Promise<CommandReply> {
    // Also saves the STOP file, so the robot starts stopped next time.
    // Like Stop ROS, it goes on if the robot doesn't answer: shutting down stops ROS too.
    const stopped = await this.#emergencyStop.stop();
    try {
      await this.#computer.powerOff();
    } catch (error) {
      return {
        ok: false,
        reason: `The computer did not shut down: ${message(error)}`,
      };
    }
    const warning = stopped.ok ? stopped.warning : stopped.reason;
    return warning === undefined ? { ok: true } : { ok: true, warning };
  }
}
