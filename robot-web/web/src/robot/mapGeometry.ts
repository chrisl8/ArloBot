import type { GridMap, Pose } from '@robot-web/shared';

export interface Point {
  x: number;
  y: number;
}

export interface Size {
  width: number;
  height: number;
}

/** Which part of the map the canvas shows. */
export interface View {
  /** The place on the map in the middle of the canvas, in metres. */
  center: Point;
  /** Pixels per metre. */
  scale: number;
}

const MIN_SCALE = 5;
const MAX_SCALE = 400;
/** For a map that has only just begun. */
const MAX_FIT_SCALE = 100;
const MARGIN = 16;

const limit = (value: number, min: number, max: number) =>
  Math.max(min, Math.min(max, value));

/** On the map y goes up, and on the canvas it goes down. */
export const toCanvas = (view: View, size: Size, point: Point): Point => ({
  x: size.width / 2 + (point.x - view.center.x) * view.scale,
  y: size.height / 2 - (point.y - view.center.y) * view.scale,
});

export const toMap = (view: View, size: Size, point: Point): Point => ({
  x: view.center.x + (point.x - size.width / 2) / view.scale,
  y: view.center.y - (point.y - size.height / 2) / view.scale,
});

/** Shows the whole map. */
export function fitMap(map: GridMap | null, size: Size): View {
  if (!map) {
    return { center: { x: 0, y: 0 }, scale: 50 };
  }
  const width = map.width * map.resolution;
  const height = map.height * map.resolution;
  return {
    center: { x: map.x + width / 2, y: map.y + height / 2 },
    scale: limit(
      Math.min(
        (size.width - 2 * MARGIN) / width,
        (size.height - 2 * MARGIN) / height,
      ),
      MIN_SCALE,
      MAX_FIT_SCALE,
    ),
  };
}

/** Puts what is at `from` on the canvas at `to`, and zooms. */
export function moveView(
  view: View,
  size: Size,
  from: Point,
  to: Point,
  zoom = 1,
): View {
  const scale = limit(view.scale * zoom, MIN_SCALE, MAX_SCALE);
  const held = toMap(view, size, from);
  return {
    scale,
    center: {
      x: held.x - (to.x - size.width / 2) / scale,
      y: held.y + (to.y - size.height / 2) / scale,
    },
  };
}

const HANDLE_DISTANCE = 48;

/** The end of a marker's arrow on the canvas, which turns it. */
export function markerHandle(view: View, size: Size, marker: Pose): Point {
  const { x, y } = toCanvas(view, size, marker);
  return {
    x: x + HANDLE_DISTANCE * Math.cos(marker.heading),
    y: y - HANDLE_DISTANCE * Math.sin(marker.heading),
  };
}
