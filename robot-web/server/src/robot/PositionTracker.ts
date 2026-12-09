import { compose, normalizeAngle, type Pose } from '@robot-web/shared';

const ODOMETRY_MEMORY_MS = 2000;
/** The lidar is a little ahead of the odometry or behind it, but not more than this. */
const MAX_TIME_DIFFERENCE_MS = 300;
/** slam_toolbox looks at several scans each second, also when the robot stands still. */
const MAX_CORRECTION_AGE_MS = 1000;

/** Where one frame is, as seen from another. */
export interface Transform {
  parent: string;
  child: string;
  /** In ms, by the robot's clock. */
  time: number;
  pose: Pose;
}

/**
 * Finds out where the robot is on the map: slam_toolbox says where the odometry
 * began (map to odom), and propeller_node how far the robot is from there (odom to base_footprint).
 */
export class PositionTracker {
  readonly #static = new Map<string, Transform>();
  #odometry: Transform[] = [];
  #correction: Transform | undefined;
  /** When the time in slam_toolbox's answer last changed, by our own clock. */
  #correctedAt = -Infinity;

  /** Those that never change, such as where the lidar is on the robot. */
  addStatic(transforms: Transform[]): void {
    for (const transform of transforms) {
      this.#static.set(transform.child, transform);
    }
  }

  /** Returns whether the robot may be somewhere else now. */
  add(transforms: Transform[]): boolean {
    let moved = false;
    for (const transform of transforms) {
      const { parent, child, time } = transform;
      if (parent === 'map' && child === 'odom') {
        // It is repeated 50 times a second, also if the lidar has stopped.
        // So only trust it once the time inside changes.
        if (this.#correction && this.#correction.time !== time) {
          this.#correctedAt = performance.now();
        }
        this.#correction = transform;
      } else if (parent === 'odom' && child === 'base_footprint') {
        const last = this.#odometry.at(-1);
        if (last && time < last.time) {
          this.#odometry = []; // The clock was set back.
        }
        this.#odometry.push(transform);
        while (
          this.#odometry[0] &&
          this.#odometry[0].time < time - ODOMETRY_MEMORY_MS
        ) {
          this.#odometry.shift();
        }
        moved = true;
      }
    }
    return moved;
  }

  /** Null if slam_toolbox is not working out the position at the moment. */
  position(): Pose | null {
    const last = this.#odometry.at(-1);
    return last ? this.#toMap(last.pose) : null;
  }

  /** Where the robot was at that time, by its own clock. */
  positionAt(time: number): Pose | null {
    const pose = this.#odometryAt(time);
    return pose && this.#toMap(pose);
  }

  /** Where a part of the robot is, as seen from base_footprint. */
  partOfRobot(frame: string): Pose | null {
    let pose: Pose = { x: 0, y: 0, heading: 0 };
    let current = frame;
    // The limit is only there in case they go round in a circle.
    for (let i = 0; i < 20 && current !== 'base_footprint'; i += 1) {
      const transform = this.#static.get(current);
      if (!transform) {
        return null;
      }
      pose = compose(transform.pose, pose);
      current = transform.parent;
    }
    return current === 'base_footprint' ? pose : null;
  }

  /** The map was replaced, so the next answer may still be about the old one. */
  forgetMap(): void {
    this.#correction = undefined;
    this.#correctedAt = -Infinity;
  }

  /**
   * The odometry has stopped. The static ones stay, because they are only sent
   * once, by another program that may still be running.
   */
  forget(): void {
    this.forgetMap();
    this.#odometry = [];
  }

  #toMap(pose: Pose): Pose | null {
    return this.#correction &&
      performance.now() - this.#correctedAt < MAX_CORRECTION_AGE_MS
      ? compose(this.#correction.pose, pose)
      : null;
  }

  #odometryAt(time: number): Pose | null {
    const after = this.#odometry.find((transform) => transform.time >= time);
    const before = this.#odometry.findLast(
      (transform) => transform.time < time,
    );
    if (after && before) {
      const part = (time - before.time) / (after.time - before.time);
      const turn = normalizeAngle(after.pose.heading - before.pose.heading);
      return {
        x: before.pose.x + part * (after.pose.x - before.pose.x),
        y: before.pose.y + part * (after.pose.y - before.pose.y),
        heading: normalizeAngle(before.pose.heading + part * turn),
      };
    }
    const nearest = after ?? before;
    return nearest && Math.abs(nearest.time - time) < MAX_TIME_DIFFERENCE_MS
      ? nearest.pose
      : null;
  }
}
