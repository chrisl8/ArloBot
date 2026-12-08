import type { Speed } from '@robot-web/shared';

/** From -1 to 1, with right and down positive like on the screen. */
export interface Position {
  x: number;
  y: number;
}

/** A thumb resting in the middle must not creep. */
const DEAD_ZONE = 0.12;

/** Keeps the knob inside the circle. */
export function toPosition(dx: number, dy: number, radius: number): Position {
  const distance = Math.max(Math.hypot(dx, dy), radius);
  return { x: dx / distance, y: dy / distance };
}

export function toSpeed({ x, y }: Position, max: Speed): Speed {
  const distance = Math.hypot(x, y);
  if (distance <= DEAD_ZONE) {
    return { linear: 0, angular: 0 };
  }
  // Starts from zero at the edge of the dead zone.
  const scale = (distance - DEAD_ZONE) / (1 - DEAD_ZONE) / distance;
  return { linear: -y * scale * max.linear, angular: -x * scale * max.angular };
}
