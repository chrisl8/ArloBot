import { spawn, type ChildProcess } from 'node:child_process';
import { once } from 'node:events';
import { mkdtempSync, rmSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { test as base, expect } from '@playwright/test';
import type { SimulatorControls } from '@robot-web/shared';

const main = join(import.meta.dirname, '../server/src/main.ts');

/** The real server with a simulated robot, in its own process so that tests can kill it. */
class RobotServer {
  readonly url: string;
  readonly #port: number;
  readonly #folder = mkdtempSync(join(tmpdir(), 'robot-web-e2e-'));
  #process: ChildProcess | undefined;

  constructor(port: number) {
    this.#port = port;
    this.url = `http://127.0.0.1:${port}`;
  }

  /** `env` adds settings, such as ROBOT_WEB_IDLE_MINUTES. */
  async start(env: Record<string, string> = {}): Promise<void> {
    this.#process = spawn(process.execPath, [main], {
      env: {
        ...process.env,
        ROBOT_WEB_PORT: String(this.#port),
        ROBOT_WEB_STATE_FOLDER: this.#folder,
        ...env,
      },
      stdio: ['ignore', 'ignore', 'inherit'],
    });
    await expect(async () => {
      expect((await fetch(`${this.url}/simulator`)).ok).toBe(true);
    }).toPass({ timeout: 10_000 });
  }

  /** Stops it the hard way, like a crash. */
  async kill(): Promise<void> {
    const child = this.#process;
    this.#process = undefined;
    if (child && child.exitCode === null && child.signalCode === null) {
      child.kill('SIGKILL');
      await once(child, 'exit');
    }
  }

  /** The connection stays open, but nothing answers. */
  freeze(): void {
    this.#process?.kill('SIGSTOP');
  }

  unfreeze(): void {
    this.#process?.kill('SIGCONT');
  }

  async control(changes: Partial<SimulatorControls>): Promise<void> {
    const response = await fetch(`${this.url}/simulator`, {
      method: 'POST',
      headers: { 'content-type': 'application/json' },
      body: JSON.stringify(changes),
    });
    expect(response.ok).toBe(true);
  }

  async dispose(): Promise<void> {
    await this.kill();
    rmSync(this.#folder, { recursive: true, force: true });
  }
}

export const test = base.extend<{ robot: RobotServer }>({
  robot: async ({}, use, testInfo) => {
    const robot = new RobotServer(18100 + testInfo.parallelIndex);
    await robot.start();
    await use(robot);
    await robot.dispose();
  },
});
export { expect };
