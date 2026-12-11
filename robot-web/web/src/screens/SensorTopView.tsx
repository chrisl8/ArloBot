import { cn } from 'cn';
import type { Level, SensorRow } from '@/robot/sensorView';

/** In cm, as the board measures. */
const ROBOT_RADIUS = 23;
/** Longer readings are cut off here, and marked. */
const SHOWN = 130;
const EDGE = ROBOT_RADIUS + SHOWN + 8;
/** PING and IR sensors share directions, so they are drawn a little apart. */
const SPREAD = { ping: -3, ir: 3 };

export const levelStroke: Record<Level, string> = {
  clear: 'stroke-muted-foreground',
  slow: 'stroke-warning',
  halt: 'stroke-destructive',
};

/** 0° is forward, which is up, and 90° is left. */
function point(degrees: number, distance: number) {
  const radians = (degrees * Math.PI) / 180;
  return { x: -Math.sin(radians) * distance, y: -Math.cos(radians) * distance };
}

function tick(degrees: number, distance: number, className: string) {
  const centre = point(degrees, ROBOT_RADIUS + distance);
  const side = point(degrees - 90, 4);
  return (
    <line
      className={className}
      x1={centre.x - side.x}
      y1={centre.y - side.y}
      x2={centre.x + side.x}
      y2={centre.y + side.y}
      strokeWidth={1.5}
    />
  );
}

export interface RayKey {
  kind: SensorRow['kind'];
  index: number;
}

/** The robot from above, with a ray for each PING and IR sensor as long as its reading. */
export function SensorTopView({
  rows,
  nearest,
  selected,
  onSelect,
}: {
  rows: SensorRow[];
  /** The board's number for the nearest sensor. It can mean a PING or an IR sensor, which point the same way. */
  nearest: number | null;
  selected: RayKey | null;
  onSelect: (key: RayKey) => void;
}) {
  const rays = rows.filter(
    (row): row is SensorRow & { kind: 'ping' | 'ir' } =>
      (row.kind === 'ping' || row.kind === 'ir') && row.sensor?.angle != null,
  );
  return (
    <svg
      viewBox={`${-EDGE} ${-EDGE} ${EDGE * 2} ${EDGE * 2}`}
      className="mx-auto aspect-square w-full max-w-sm touch-manipulation"
      role="img"
      aria-label="The sensors seen from above, front at the top"
    >
      {[50, 100].map((distance) => (
        <g key={distance}>
          <circle
            r={ROBOT_RADIUS + distance}
            className="fill-none stroke-border"
            strokeDasharray="3 4"
          />
          <text
            x={3}
            y={-(ROBOT_RADIUS + distance) - 3}
            className="fill-muted-foreground text-[9px]"
          >
            {distance} cm
          </text>
        </g>
      ))}
      <circle r={ROBOT_RADIUS} className="fill-card stroke-foreground" />
      <path
        d={`M 0 ${-ROBOT_RADIUS + 4} l -6 10 h 12 z`}
        className="fill-foreground"
      />
      {rays.map((row) => {
        const angle = (row.sensor?.angle ?? 0) + SPREAD[row.kind];
        const length = Math.min(row.value, SHOWN);
        const start = point(angle, ROBOT_RADIUS);
        const end = point(angle, ROBOT_RADIUS + length);
        const isSelected =
          selected?.kind === row.kind && selected.index === row.index;
        const isNearest = nearest === row.index && row.sensor?.slowDown != null;
        const width = row.kind === 'ping' ? 4 : 2;
        const label = `${row.kind === 'ping' ? 'PING' : 'IR'} ${row.index + 1}, ${row.name}: ${row.value} cm`;
        return (
          <g
            key={`${row.kind}${row.index}`}
            role="button"
            tabIndex={0}
            aria-label={label}
            aria-pressed={isSelected}
            className={cn(
              'cursor-pointer outline-none',
              selected && !isSelected && 'opacity-40',
            )}
            onClick={() => onSelect(row)}
            onKeyDown={(event) => {
              if (event.key === 'Enter' || event.key === ' ') {
                event.preventDefault();
                onSelect(row);
              }
            }}
          >
            <title>{label}</title>
            {(isNearest || isSelected) && (
              <line
                x1={start.x}
                y1={start.y}
                x2={end.x}
                y2={end.y}
                className="stroke-foreground"
                strokeWidth={width + 4}
                strokeLinecap="round"
              />
            )}
            <line
              x1={start.x}
              y1={start.y}
              x2={end.x}
              y2={end.y}
              className={levelStroke[row.level]}
              strokeWidth={width}
              strokeLinecap="round"
            />
            {row.value > SHOWN && (
              <circle
                cx={end.x}
                cy={end.y}
                r={width + 1}
                className={cn('fill-card', levelStroke[row.level])}
              />
            )}
            {row.sensor?.slowDown != null &&
              tick(angle, row.sensor.slowDown, 'stroke-warning')}
            {row.sensor?.halt != null &&
              tick(angle, row.sensor.halt, 'stroke-destructive')}
            {/* Easier to tap than the ray. */}
            <line
              x1={start.x}
              y1={start.y}
              x2={point(angle, ROBOT_RADIUS + SHOWN).x}
              y2={point(angle, ROBOT_RADIUS + SHOWN).y}
              stroke="transparent"
              strokeWidth={14}
            />
          </g>
        );
      })}
    </svg>
  );
}
