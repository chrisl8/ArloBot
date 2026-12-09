import {
  mkdirSync,
  readdirSync,
  readFileSync,
  renameSync,
  rmSync,
  statSync,
  writeFileSync,
} from 'node:fs';
import { join } from 'node:path';
import { nameSchema, poseSchema, type SavedMap } from '@robot-web/shared';
import { z } from 'zod';

export const HOME = 'Home';
/** Not a valid name, so it can never be in the list or replace a map. */
const UNFINISHED = '.unfinished';
/** The two files that slam_toolbox makes of a map. */
const EXTENSIONS = ['.data', '.posegraph'] as const;

const waypointsSchema = z.record(nameSchema, poseSchema);
export type Waypoints = z.infer<typeof waypointsSchema>;

const hasContent = (path: string) =>
  (statSync(path, { throwIfNoEntry: false })?.size ?? 0) > 0;

/**
 * The saved maps, and the waypoints that belong to each.
 * slam_toolbox exits if it has to load an incomplete map, so those must never be in the list.
 */
export class MapFiles {
  readonly #mapFolder: string;
  readonly #waypointFolder: string;

  constructor(mapFolder: string, waypointFolder: string) {
    this.#mapFolder = mapFolder;
    this.#waypointFolder = waypointFolder;
  }

  list(): SavedMap[] {
    let files: string[];
    try {
      files = readdirSync(this.#mapFolder);
    } catch {
      return []; // There is no folder before the first map.
    }
    return files
      .filter((file) => file.endsWith('.posegraph'))
      .map((file) => file.slice(0, -'.posegraph'.length))
      .filter((name) => nameSchema.safeParse(name).success && this.has(name))
      .sort((a, b) => a.localeCompare(b))
      .map((name) => ({ name }));
  }

  has(name: string): boolean {
    return EXTENSIONS.every((end) => hasContent(this.path(name) + end));
  }

  /** What slam_toolbox wants to know: the path without an extension. */
  path(name: string): string {
    return join(this.#mapFolder, name);
  }

  /** Returns where to save a map before it gets its name. */
  beginSave(): string {
    mkdirSync(this.#mapFolder, { recursive: true });
    this.#remove(UNFINISHED);
    return this.path(UNFINISHED);
  }

  /** Throws if the map was not really written, and then leaves the old one alone. */
  finishSave(name: string, waypoints: Waypoints): void {
    if (!this.has(UNFINISHED)) {
      throw new Error('slam_toolbox did not write the map');
    }
    // The posegraph goes first and comes back last, so that an interruption can't mix two maps.
    rmSync(`${this.path(name)}.posegraph`, { force: true });
    this.writeWaypoints(name, waypoints);
    for (const end of EXTENSIONS) {
      renameSync(this.path(UNFINISHED) + end, this.path(name) + end);
    }
  }

  delete(name: string): void {
    this.#remove(name);
    rmSync(this.#waypointFile(name), { force: true });
  }

  /** A map that was saved without this server has only Home, where maps normally begin. */
  readWaypoints(name: string): Waypoints {
    const file = this.#waypointFile(name);
    const home = { [HOME]: { x: 0, y: 0, heading: 0 } };
    if (!statSync(file, { throwIfNoEntry: false })) {
      return home;
    }
    try {
      const content: unknown = JSON.parse(readFileSync(file, 'utf8'));
      return { ...home, ...waypointsSchema.parse(content) };
    } catch (error) {
      throw new Error(`The waypoints of ${name} can't be read`, {
        cause: error,
      });
    }
  }

  writeWaypoints(name: string, waypoints: Waypoints): void {
    mkdirSync(this.#waypointFolder, { recursive: true });
    const file = this.#waypointFile(name);
    writeFileSync(`${file}.new`, `${JSON.stringify(waypoints, null, 2)}\n`);
    renameSync(`${file}.new`, file);
  }

  #waypointFile(name: string): string {
    return join(this.#waypointFolder, `${name}.json`);
  }

  #remove(name: string): void {
    for (const end of [...EXTENSIONS].reverse()) {
      rmSync(this.path(name) + end, { force: true });
    }
  }
}
