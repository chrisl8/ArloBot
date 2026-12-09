import { useEffect, useRef, useState, type PointerEvent } from 'react';
import {
  compose,
  UNKNOWN_CELL,
  type GridMap,
  type LidarScan,
  type MapWaypoints,
  type Path,
  type Pose,
} from '@robot-web/shared';
import { LocateFixed, Maximize } from 'lucide-react';
import { Button } from '@/components/ui/button';
import {
  fitMap,
  moveView,
  markerHandle,
  toCanvas,
  toMap,
  type Point,
  type Size,
  type View,
} from '@/robot/mapGeometry';

/** In metres, about the size of the real one. */
const ROBOT_RADIUS = 0.23;
const MIN_ROBOT_PIXELS = 9;
/** A finger is not exact. */
const TOUCH_RADIUS = 26;
/** Moving further than this is not a tap. */
const TAP_DISTANCE = 8;

/** One pixel for each cell. */
function drawCells(map: GridMap): HTMLCanvasElement {
  const canvas = document.createElement('canvas');
  canvas.width = map.width;
  canvas.height = map.height;
  const context = canvas.getContext('2d');
  if (!context) {
    return canvas;
  }
  const image = context.createImageData(map.width, map.height);
  map.cells.forEach((cell, index) => {
    if (cell === UNKNOWN_CELL) {
      return; // Transparent
    }
    const column = index % map.width;
    // The image starts at the top, and the map at the bottom.
    const row = map.height - 1 - Math.floor(index / map.width);
    const brightness = 62 + 1.7 * Math.min(cell, 100);
    image.data.set(
      [brightness - 6, brightness, brightness + 8, 255],
      4 * (row * map.width + column),
    );
  });
  context.putImageData(image, 0, 0);
  return canvas;
}

interface Drawing {
  map: GridMap | null;
  scan: LidarScan | null;
  path: Path | null;
  position: Pose | null;
  waypoints: NonNullable<MapWaypoints['places']>;
  /** Where the robot is going. */
  goal: Pose | null;
  /** The chosen place, which can be dragged and turned. */
  marker: Pose | null;
}

function drawMarker(
  context: CanvasRenderingContext2D,
  place: Point,
  handle: Point | null,
  color: string,
): void {
  context.strokeStyle = color;
  context.fillStyle = color;
  context.lineWidth = 3;
  if (handle) {
    context.beginPath();
    context.moveTo(place.x, place.y);
    context.lineTo(handle.x, handle.y);
    context.stroke();
    context.beginPath();
    context.arc(handle.x, handle.y, 8, 0, 2 * Math.PI);
    context.fill();
  }
  context.beginPath();
  context.arc(place.x, place.y, 11, 0, 2 * Math.PI);
  context.stroke();
  context.beginPath();
  context.arc(place.x, place.y, 4, 0, 2 * Math.PI);
  context.fill();
}

function draw(
  canvas: HTMLCanvasElement,
  size: Size,
  view: View,
  cells: HTMLCanvasElement | null,
  { map, scan, path, position, waypoints, goal, marker }: Drawing,
): void {
  const context = canvas.getContext('2d');
  if (!context) {
    return;
  }
  const ratio = window.devicePixelRatio;
  canvas.width = Math.round(size.width * ratio); // This also clears it
  canvas.height = Math.round(size.height * ratio);
  context.scale(ratio, ratio);
  const style = getComputedStyle(canvas);
  const color = (name: string) => style.getPropertyValue(name);

  if (map && cells) {
    const top = { x: map.x, y: map.y + map.height * map.resolution };
    const corner = toCanvas(view, size, top);
    const cellSize = map.resolution * view.scale;
    context.imageSmoothingEnabled = false;
    context.drawImage(
      cells,
      corner.x,
      corner.y,
      map.width * cellSize,
      map.height * cellSize,
    );
  }

  if (scan) {
    context.fillStyle = color('--lidar');
    for (let i = 0; i + 1 < scan.points.length; i += 2) {
      const point = toCanvas(
        view,
        size,
        compose(scan.position, {
          x: scan.points[i] ?? 0,
          y: scan.points[i + 1] ?? 0,
          heading: 0,
        }),
      );
      context.fillRect(point.x - 1, point.y - 1, 2, 2);
    }
  }

  context.font = `13px ${style.fontFamily}`;
  context.textBaseline = 'middle';
  context.lineWidth = 4;
  context.lineJoin = 'round';
  for (const { name, position: there } of waypoints) {
    const { x, y } = toCanvas(view, size, there);
    context.strokeStyle = color('--card'); // Readable on walls too
    context.fillStyle = color('--foreground');
    context.beginPath();
    context.arc(x, y, 5, 0, 2 * Math.PI);
    context.stroke();
    context.fill();
    context.strokeText(name, x + 12, y - 14);
    context.fillText(name, x + 12, y - 14);
  }

  if (path) {
    context.strokeStyle = color('--ok');
    context.lineWidth = 3;
    context.beginPath();
    for (let i = 0; i + 1 < path.length; i += 2) {
      const point = toCanvas(view, size, {
        x: path[i] ?? 0,
        y: path[i + 1] ?? 0,
      });
      context.lineTo(point.x, point.y);
    }
    context.stroke();
  }
  if (goal) {
    drawMarker(context, toCanvas(view, size, goal), null, color('--ok'));
  }

  if (position) {
    const { x, y } = toCanvas(view, size, position);
    const radius = Math.max(ROBOT_RADIUS * view.scale, MIN_ROBOT_PIXELS);
    context.save();
    context.translate(x, y);
    context.rotate(-position.heading);
    context.beginPath();
    context.arc(0, 0, radius, 0, 2 * Math.PI);
    context.fillStyle = color('--primary');
    context.fill();
    // It points ahead.
    context.beginPath();
    context.moveTo(radius * 0.75, 0);
    context.lineTo(-radius * 0.45, radius * 0.55);
    context.lineTo(-radius * 0.45, -radius * 0.55);
    context.fillStyle = color('--primary-foreground');
    context.fill();
    context.restore();
  }

  if (marker) {
    drawMarker(
      context,
      toCanvas(view, size, marker),
      markerHandle(view, size, marker),
      color('--foreground'),
    );
  }
}

const middle = (points: Point[]): Point => ({
  x: points.reduce((sum, { x }) => sum + x, 0) / points.length,
  y: points.reduce((sum, { y }) => sum + y, 0) / points.length,
});

const spread = ([a, b]: Point[]) =>
  a && b ? Math.max(1, Math.hypot(a.x - b.x, a.y - b.y)) : 1;

/** Drag to move, pinch or scroll to zoom, and tap to choose a place. */
export function MapCanvas({
  onTap,
  onMarker,
  ...drawing
}: Drawing & {
  onTap: (point: Point) => void;
  /** The marker was dragged or turned. */
  onMarker: (marker: Pose) => void;
}) {
  const { map, position, marker } = drawing;
  const canvas = useRef<HTMLCanvasElement>(null);
  const cells = useRef<{ map: GridMap; canvas: HTMLCanvasElement }>(null);
  const [size, setSize] = useState<Size>({ width: 0, height: 0 });
  /** Null shows the whole map, also while it grows. */
  const [chosenView, setChosenView] = useState<View | null>(null);
  const fingers = useRef(new Map<number, Point>());
  const dragging = useRef<'view' | 'marker' | 'handle'>('view');
  /** Where a touch began, as long as it can still be a tap. */
  const tap = useRef<Point>(null);
  const view = chosenView ?? fitMap(map, size);

  const change = (from: Point, to: Point, zoom?: number) =>
    setChosenView((current) =>
      moveView(current ?? fitMap(map, size), size, from, to, zoom),
    );

  useEffect(() => {
    const element = canvas.current;
    if (!element) {
      return;
    }
    const observer = new ResizeObserver(() =>
      setSize({ width: element.clientWidth, height: element.clientHeight }),
    );
    observer.observe(element);
    return () => observer.disconnect();
  }, []);

  useEffect(() => {
    const element = canvas.current;
    if (!element) {
      return;
    }
    const zoom = (event: WheelEvent) => {
      event.preventDefault(); // React can't do this, and the page would scroll.
      const point = { x: event.offsetX, y: event.offsetY };
      const factor = Math.exp(-event.deltaY / 500);
      setChosenView((current) =>
        moveView(current ?? fitMap(map, size), size, point, point, factor),
      );
    };
    element.addEventListener('wheel', zoom, { passive: false });
    return () => element.removeEventListener('wheel', zoom);
  }, [map, size]);

  useEffect(() => {
    if (!canvas.current) {
      return;
    }
    if (!map) {
      cells.current = null;
    } else if (cells.current?.map !== map) {
      cells.current = { map, canvas: drawCells(map) };
    }
    draw(canvas.current, size, view, cells.current?.canvas ?? null, drawing);
  });

  const locate = (event: PointerEvent): Point => {
    const box = event.currentTarget.getBoundingClientRect();
    return { x: event.clientX - box.x, y: event.clientY - box.y };
  };
  const release = (event: PointerEvent) => {
    fingers.current.delete(event.pointerId);
  };

  return (
    <div className="relative min-h-64 grow overflow-hidden rounded-xl border bg-card">
      <canvas
        ref={canvas}
        role="img"
        aria-label="Map"
        className="absolute inset-0 size-full cursor-grab touch-none active:cursor-grabbing"
        onPointerDown={(event) => {
          if (event.button === 0 && fingers.current.size < 2) {
            event.currentTarget.setPointerCapture(event.pointerId);
            const point = locate(event);
            const near = (other: Point) =>
              Math.hypot(point.x - other.x, point.y - other.y) < TOUCH_RADIUS;
            fingers.current.set(event.pointerId, point);
            dragging.current = 'view';
            tap.current = null;
            if (fingers.current.size === 1) {
              if (marker && near(markerHandle(view, size, marker))) {
                dragging.current = 'handle';
              } else if (marker && near(toCanvas(view, size, marker))) {
                dragging.current = 'marker';
              } else {
                tap.current = point;
              }
            }
          }
        }}
        onPointerMove={(event) => {
          if (!fingers.current.has(event.pointerId)) {
            return;
          }
          const point = locate(event);
          const start = tap.current;
          if (
            start &&
            Math.hypot(point.x - start.x, point.y - start.y) < TAP_DISTANCE
          ) {
            return;
          }
          tap.current = null;
          const before = [...fingers.current.values()];
          fingers.current.set(event.pointerId, point);
          if (marker && dragging.current !== 'view') {
            const { x, y } = toMap(view, size, point);
            onMarker(
              dragging.current === 'marker'
                ? { ...marker, x, y }
                : {
                    ...marker,
                    heading: Math.atan2(y - marker.y, x - marker.x),
                  },
            );
            return;
          }
          const after = [...fingers.current.values()];
          change(middle(before), middle(after), spread(after) / spread(before));
        }}
        onPointerUp={(event) => {
          if (tap.current && fingers.current.has(event.pointerId)) {
            onTap(toMap(view, size, tap.current));
          }
          tap.current = null;
          release(event);
        }}
        onPointerCancel={release}
        onLostPointerCapture={release}
      />
      <div className="absolute top-2 right-2 flex flex-col gap-2">
        <Button
          variant="secondary"
          className="size-11"
          aria-label="Show the whole map"
          onClick={() => setChosenView(null)}
        >
          <Maximize />
        </Button>
        <Button
          variant="secondary"
          className="size-11"
          aria-label="Centre on the robot"
          disabled={!position}
          onClick={() => {
            if (position) {
              setChosenView({
                center: position,
                scale: Math.max(view.scale, 60),
              });
            }
          }}
        >
          <LocateFixed />
        </Button>
      </div>
    </div>
  );
}
