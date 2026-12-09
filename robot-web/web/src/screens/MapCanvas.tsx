import { useEffect, useRef, useState, type PointerEvent } from 'react';
import {
  compose,
  UNKNOWN_CELL,
  type GridMap,
  type LidarScan,
  type Pose,
} from '@robot-web/shared';
import { LocateFixed, Maximize } from 'lucide-react';
import { Button } from '@/components/ui/button';
import {
  fitMap,
  moveView,
  toCanvas,
  type Point,
  type Size,
  type View,
} from '@/robot/mapGeometry';

/** In metres, about the size of the real one. */
const ROBOT_RADIUS = 0.23;
const MIN_ROBOT_PIXELS = 9;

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
  cells: HTMLCanvasElement | null;
  scan: LidarScan | null;
  position: Pose | null;
}

function draw(
  canvas: HTMLCanvasElement,
  size: Size,
  view: View,
  { map, cells, scan, position }: Drawing,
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
}

const middle = (points: Point[]): Point => ({
  x: points.reduce((sum, { x }) => sum + x, 0) / points.length,
  y: points.reduce((sum, { y }) => sum + y, 0) / points.length,
});

const spread = ([a, b]: Point[]) =>
  a && b ? Math.max(1, Math.hypot(a.x - b.x, a.y - b.y)) : 1;

/** Drag to move, and pinch or scroll to zoom. */
export function MapCanvas({
  map,
  scan,
  position,
}: {
  map: GridMap | null;
  scan: LidarScan | null;
  position: Pose | null;
}) {
  const canvas = useRef<HTMLCanvasElement>(null);
  const cells = useRef<{ map: GridMap; canvas: HTMLCanvasElement }>(null);
  const [size, setSize] = useState<Size>({ width: 0, height: 0 });
  /** Null shows the whole map, also while it grows. */
  const [chosenView, setChosenView] = useState<View | null>(null);
  const fingers = useRef(new Map<number, Point>());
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
    draw(canvas.current, size, view, {
      map,
      cells: cells.current?.canvas ?? null,
      scan,
      position,
    });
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
            fingers.current.set(event.pointerId, locate(event));
          }
        }}
        onPointerMove={(event) => {
          if (!fingers.current.has(event.pointerId)) {
            return;
          }
          const before = [...fingers.current.values()];
          fingers.current.set(event.pointerId, locate(event));
          const after = [...fingers.current.values()];
          change(middle(before), middle(after), spread(after) / spread(before));
        }}
        onPointerUp={release}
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
