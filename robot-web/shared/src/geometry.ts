/** A place and a direction, in metres and radians. Zero is along x, and left is positive. */
export interface Pose {
  x: number;
  y: number;
  heading: number;
}

/** The same angle, between -π and π. */
export const normalizeAngle = (angle: number): number =>
  Math.atan2(Math.sin(angle), Math.cos(angle));

/** Where something is that is at `pose` as seen from `frame`. */
export function compose(frame: Pose, pose: Pose): Pose {
  const cos = Math.cos(frame.heading);
  const sin = Math.sin(frame.heading);
  return {
    x: frame.x + cos * pose.x - sin * pose.y,
    y: frame.y + sin * pose.x + cos * pose.y,
    heading: normalizeAngle(frame.heading + pose.heading),
  };
}

/** compose(inverse(pose), pose) is zero. */
export function inverse({ x, y, heading }: Pose): Pose {
  const cos = Math.cos(heading);
  const sin = Math.sin(heading);
  return {
    x: -cos * x - sin * y,
    y: sin * x - cos * y,
    heading: normalizeAngle(-heading),
  };
}
