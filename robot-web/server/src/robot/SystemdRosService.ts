import { execFile } from 'node:child_process';
import { promisify, stripVTControlCharacters } from 'node:util';
import type { RosService, ServiceReport } from './RosService.ts';

/** See systemd/robot-base.service in the repository. */
const SERVICE = 'robot-base';
const TIMEOUT_MS = 3000;
const LOG_LINES = 20;
const MAX_LINE_LENGTH = 300;

/** Runs a program, without a shell, and returns its output. */
export type Run = (program: string, args: string[]) => Promise<string>;

const run: Run = async (program, args) => {
  const { stdout } = await promisify(execFile)(program, args, {
    timeout: TIMEOUT_MS,
  });
  return stdout;
};

const states: Record<string, ServiceReport['state'] | undefined> = {
  inactive: 'stopped',
  activating: 'active',
  active: 'active',
  deactivating: 'stopping',
  failed: 'failed',
};

export class SystemdRosService implements RosService {
  readonly #run: Run;
  #failure: { invocation: string; log: string[] } | undefined;
  /** So that the same problem is only logged once. */
  #problem: string | undefined;

  constructor(runProgram: Run = run) {
    this.#run = runProgram;
  }

  async read(): Promise<ServiceReport | null> {
    try {
      const report = await this.#read();
      this.#problem = undefined;
      return report;
    } catch (error) {
      const problem = error instanceof Error ? error.message : String(error);
      if (problem !== this.#problem) {
        this.#problem = problem;
        console.error(`Unable to read the state of ${SERVICE}: ${problem}`);
      }
      return null;
    }
  }

  async start(): Promise<void> {
    await this.#systemctl('start', '--no-block');
  }

  async stop(): Promise<void> {
    await this.#systemctl('stop', '--no-block');
  }

  close(): void {
    // Nothing to do: ROS keeps running without us.
  }

  async #read(): Promise<ServiceReport> {
    const output = await this.#systemctl(
      'show',
      '--property=LoadState,ActiveState,InvocationID',
    );
    const properties = new Map(
      output.split('\n').map((line) => {
        const [name = '', value = ''] = line.split('=', 2);
        return [name, value];
      }),
    );
    const loadState = properties.get('LoadState');
    if (loadState !== 'loaded') {
      throw new Error(`it is ${loadState}`);
    }
    const activeState = properties.get('ActiveState') ?? '';
    const state = states[activeState];
    if (state === undefined) {
      throw new Error(`unknown state "${activeState}"`);
    }
    const invocation = properties.get('InvocationID') ?? '';
    return {
      state,
      invocation,
      log: state === 'failed' ? await this.#readLog(invocation) : [],
    };
  }

  async #readLog(invocation: string): Promise<string[]> {
    if (this.#failure?.invocation !== invocation) {
      let log: string[];
      try {
        const output = await this.#run('journalctl', [
          '--user',
          '--no-pager',
          '--output=cat',
          `--lines=${LOG_LINES}`,
          `_SYSTEMD_INVOCATION_ID=${invocation}`,
        ]);
        log = stripVTControlCharacters(output)
          .split('\n')
          .filter((line) => line.trim() !== '')
          .map((line) => line.slice(0, MAX_LINE_LENGTH));
      } catch (error) {
        console.error(error);
        return ['The log could not be read'];
      }
      this.#failure = { invocation, log };
    }
    return this.#failure.log;
  }

  #systemctl(command: string, option: string): Promise<string> {
    return this.#run('systemctl', ['--user', command, option, SERVICE]);
  }
}
