import { mkdirSync, rmSync, statSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

/** The saved stop request, so that a restart does not release the robot. */
export class StopFile {
  readonly #folder: string;
  readonly #path: string;

  constructor(folder: string) {
    this.#folder = folder;
    this.#path = join(folder, 'STOP');
  }

  exists(): boolean {
    try {
      return statSync(this.#path, { throwIfNoEntry: false }) !== undefined;
    } catch {
      return true; // If we can't tell, stay stopped.
    }
  }

  // These are synchronous so that a quick stop/resume/stop can't end up out of order.
  save(): void {
    mkdirSync(this.#folder, { recursive: true });
    writeFileSync(this.#path, 'STOP\n');
  }

  remove(): void {
    rmSync(this.#path, { force: true });
  }
}
