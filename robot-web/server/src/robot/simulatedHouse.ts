import type { Pose } from '@robot-web/shared';

const ROBOT_RADIUS = 0.23;
const RAYS = 360;

/** From x1, y1 to x2, y2 in metres. The robot starts at 0, 0 and faces a doorway. */
type Wall = readonly [number, number, number, number];

const box = (
  left: number,
  bottom: number,
  right: number,
  top: number,
): Wall[] => [
  [left, bottom, right, bottom],
  [right, bottom, right, top],
  [right, top, left, top],
  [left, top, left, bottom],
];

const walls: Wall[] = [
  ...box(-1, -4, 9, 4),
  // The living room is at the bottom left, and the other room on that side is behind this wall.
  [-1, 1.5, 1, 1.5],
  [2, 1.5, 5, 1.5],
  // The doorway ahead
  [5, -4, 5, -0.5],
  [5, 0.5, 5, 4],
  // Furniture
  ...box(2, -3, 3.5, -2),
  ...box(7, 2.5, 8.5, 3.2),
];

function distanceToWall({ x, y }: Pose, [x1, y1, x2, y2]: Wall): number {
  const dx = x2 - x1;
  const dy = y2 - y1;
  const along = ((x - x1) * dx + (y - y1) * dy) / (dx * dx + dy * dy);
  const nearest = Math.max(0, Math.min(1, along));
  return Math.hypot(x1 + nearest * dx - x, y1 + nearest * dy - y);
}

/** Whether the robot fits there. */
export const hasRoom = (place: Pose): boolean =>
  walls.every((wall) => distanceToWall(place, wall) > ROBOT_RADIUS);

/** How far a beam from there goes. */
function castRay({ x, y, heading }: Pose): number {
  const dx = Math.cos(heading);
  const dy = Math.sin(heading);
  let nearest = Infinity;
  for (const [x1, y1, x2, y2] of walls) {
    const wallX = x2 - x1;
    const wallY = y2 - y1;
    const cross = dx * wallY - dy * wallX;
    if (cross === 0) {
      continue; // Parallel
    }
    const distance = ((x1 - x) * wallY - (y1 - y) * wallX) / cross;
    const along = ((x1 - x) * dy - (y1 - y) * dx) / cross;
    if (distance > 0 && along >= 0 && along <= 1) {
      nearest = Math.min(nearest, distance);
    }
  }
  return nearest;
}

/** x and y of each point that the lidar sees, as seen from the robot. */
export function scanHouse(place: Pose): number[] {
  const points: number[] = [];
  for (let ray = 0; ray < RAYS; ray += 1) {
    const angle = (ray / RAYS) * 2 * Math.PI;
    const distance = castRay({ ...place, heading: place.heading + angle });
    if (Number.isFinite(distance)) {
      points.push(distance * Math.cos(angle), distance * Math.sin(angle));
    }
  }
  return points;
}
