import {
  compose,
  normalizeAngle,
  UNKNOWN_CELL,
  type GridMap,
  type Pose,
} from '@robot-web/shared';

const RESOLUTION = 0.05;
/** In cells. The map begins in the middle. */
const SIZE = 600;
const FREE = 0;
const OCCUPIED = 100;
/** Like slam_toolbox, only use a scan after moving this far. */
const MIN_DISTANCE = 0.1;
const MIN_TURN = 0.1;

const toCell = (metres: number) => Math.floor(metres / RESOLUTION) + SIZE / 2;

/** A map made from lidar scans. */
export class SimulatedMap {
  readonly #cells: Uint8Array;
  #lastPosition: Pose | undefined;
  #left = SIZE;
  #right = 0;
  #bottom = SIZE;
  #top = 0;

  /** Give it the cells of a saved map to load it. */
  constructor(cells?: Uint8Array) {
    this.#cells = new Uint8Array(SIZE * SIZE).fill(UNKNOWN_CELL);
    cells?.forEach((cell, index) => {
      if (cell !== UNKNOWN_CELL) {
        this.#setCell(index % SIZE, Math.floor(index / SIZE), cell);
      }
    });
  }

  /** For saving it. */
  get cells(): Uint8Array {
    return this.#cells;
  }

  /** Whether a scan from there would add something. */
  needs(position: Pose): boolean {
    const last = this.#lastPosition;
    return (
      !last ||
      Math.hypot(position.x - last.x, position.y - last.y) > MIN_DISTANCE ||
      Math.abs(normalizeAngle(position.heading - last.heading)) > MIN_TURN
    );
  }

  add(position: Pose, points: number[]): void {
    this.#lastPosition = position;
    for (let i = 0; i + 1 < points.length; i += 2) {
      const end = compose(position, {
        x: points[i] ?? 0,
        y: points[i + 1] ?? 0,
        heading: 0,
      });
      const dx = end.x - position.x;
      const dy = end.y - position.y;
      const steps = Math.ceil(Math.hypot(dx, dy) / RESOLUTION);
      for (let step = 0; step < steps; step += 1) {
        const part = step / steps;
        this.#set(position.x + part * dx, position.y + part * dy, FREE);
      }
      this.#set(end.x, end.y, OCCUPIED);
    }
  }

  /** Only the part that is known. */
  toGridMap(): GridMap {
    const width = this.#right - this.#left + 1;
    const height = this.#top - this.#bottom + 1;
    const cells = new Uint8Array(width * height);
    for (let row = 0; row < height; row += 1) {
      const start = (this.#bottom + row) * SIZE + this.#left;
      cells.set(this.#cells.subarray(start, start + width), row * width);
    }
    return {
      width,
      height,
      resolution: RESOLUTION,
      x: (this.#left - SIZE / 2) * RESOLUTION,
      y: (this.#bottom - SIZE / 2) * RESOLUTION,
      cells,
    };
  }

  #set(x: number, y: number, value: number): void {
    this.#setCell(toCell(x), toCell(y), value);
  }

  #setCell(column: number, row: number, value: number): void {
    if (column < 0 || column >= SIZE || row < 0 || row >= SIZE) {
      return;
    }
    const index = row * SIZE + column;
    // A beam along a wall must not erase it.
    if (this.#cells[index] !== OCCUPIED) {
      this.#cells[index] = value;
    }
    this.#left = Math.min(this.#left, column);
    this.#right = Math.max(this.#right, column);
    this.#bottom = Math.min(this.#bottom, row);
    this.#top = Math.max(this.#top, row);
  }
}
