import { EventEmitter } from 'node:events';
import type { GridMap, LidarScan, Path } from '@robot-web/shared';
import { FreshValue } from './FreshValue.ts';
import type { RobotAdapter } from './RobotAdapter.ts';

/** slam_toolbox sends the map every 5 seconds. */
const MAP_TIMEOUT_MS = 15_000;
const SCAN_TIMEOUT_MS = 2000;
/** Nav2 plans again every second. */
const PATH_TIMEOUT_MS = 5000;
const MIN_SCAN_INTERVAL_MS = 190;

const sameMap = (a: GridMap, b: GridMap) =>
  a.width === b.width &&
  a.height === b.height &&
  a.resolution === b.resolution &&
  a.x === b.x &&
  a.y === b.y &&
  Buffer.compare(a.cells, b.cells) === 0;

/** To the centimetre, which is much shorter to send. */
const round = (value: number) => Math.round(value * 100) / 100;

/**
 * The map and the lidar points, for the browsers that show them.
 * They are only fetched while there are any, because they are a lot of data.
 */
export class MapFeed extends EventEmitter<{
  map: [map: GridMap | null];
  scan: [scan: LidarScan | null];
  path: [path: Path | null];
}> {
  readonly #robot: RobotAdapter;
  readonly #browsers = new Set<string>();
  #sentMap: GridMap | null = null;
  #lastScanTime = -Infinity;
  readonly #map = new FreshValue<GridMap>(MAP_TIMEOUT_MS, () => {
    if (this.#map.value !== this.#sentMap) {
      this.#sentMap = this.#map.value;
      this.emit('map', this.#sentMap);
    }
  });
  readonly #scan = new FreshValue<LidarScan>(SCAN_TIMEOUT_MS, () =>
    this.emit('scan', this.#scan.value),
  );

  readonly #path = new FreshValue<Path>(PATH_TIMEOUT_MS, () =>
    this.emit('path', this.#path.value),
  );

  constructor(robot: RobotAdapter) {
    super();
    this.#robot = robot;
    robot.on('map', (map) => {
      if (this.#browsers.size > 0) {
        const current = this.#map.value;
        this.#map.set(current && sameMap(current, map) ? current : map);
      }
    });
    robot.on('scan', ({ position, points }) => {
      const now = performance.now();
      if (
        this.#browsers.size > 0 &&
        now - this.#lastScanTime >= MIN_SCAN_INTERVAL_MS
      ) {
        this.#lastScanTime = now;
        this.#scan.set({ position, points: points.map(round) });
      }
    });
    robot.on('path', (path) => {
      if (this.#browsers.size > 0) {
        this.#path.set(path.map(round));
      }
    });
    robot.on('navigating', (active) => {
      if (!active) {
        this.#path.clear();
      }
    });
    robot.on('connection', (connected) => {
      if (!connected) {
        this.#clear();
      }
    });
  }

  get map(): GridMap | null {
    return this.#map.value;
  }

  get scan(): LidarScan | null {
    return this.#scan.value;
  }

  get path(): Path | null {
    return this.#path.value;
  }

  watch(browser: string, watching: boolean): void {
    const watched = this.#browsers.size > 0;
    if (watching) {
      this.#browsers.add(browser);
    } else {
      this.#browsers.delete(browser);
    }
    const watchedNow = this.#browsers.size > 0;
    if (watchedNow !== watched) {
      this.#robot.watchMap(watchedNow);
      if (!watchedNow) {
        this.#clear(); // They would be old when somebody looks again.
      }
    }
  }

  /** The map is being replaced, so nobody should compare the lidar points with the old one. */
  forget(): void {
    this.#clear();
  }

  close(): void {
    this.removeAllListeners();
    this.#clear();
  }

  #clear(): void {
    this.#map.clear();
    this.#scan.clear();
    this.#path.clear();
  }
}
