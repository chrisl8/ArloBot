import type {
  DistanceSensor,
  SensorLayout,
  SensorReadings,
} from '@robot-web/shared';

/** How much history the screen keeps and judges. */
export const HISTORY_MS = 30_000;
/** A sensor that reads the same for this long, while others change, is marked stuck. */
export const STUCK_MS = 25_000;
/** This many big jumps in the history mark a sensor as jumping. */
export const JUMPS = 3;
/** The gyro drift is only worked out over a stretch at least this long. */
export const DRIFT_MIN_MS = 10_000;
/** Odometry heading changes smaller than this, in radians, count as standing still. */
const STILL = 0.002;

/** One report, as the browser received it. */
export interface Snapshot {
  /** Date.now() when it arrived. */
  time: number;
  readings: SensorReadings;
  /** Radians, from the status. Null when unknown. */
  heading: number | null;
  gyroHeading: number | null;
}

export type Kind = 'ping' | 'ir' | 'cliff' | 'floor';

/** What a reading means for the board. */
export type Level = 'clear' | 'slow' | 'halt';

export interface SensorRow {
  kind: Kind;
  /** Its place in the board's list (ping, ir or floor), from 0. */
  index: number;
  name: string;
  /** Null for floor sensors and when the layout doesn't match. */
  sensor: DistanceSensor | null;
  value: number;
  level: Level;
  lowest: number;
  highest: number;
  /** How often the reading changed in the history. */
  changes: number;
  /** The values in the history, oldest first. */
  values: number[];
  stuck: boolean;
  jumping: boolean;
  /** 0 or 255, the ends of what the board can send. */
  extreme: boolean;
}

/** Changes at least this big, in cm, count as jumps. Guesses, to be adjusted on the robot. */
const JUMP_CM: Record<Kind, number> = {
  ping: 100,
  ir: 25,
  cliff: 50,
  floor: Infinity,
};

export function levelOf(sensor: DistanceSensor | null, value: number): Level {
  if (!sensor) {
    return 'clear';
  }
  if (sensor.cliff !== null) {
    return value > sensor.cliff ? 'halt' : 'clear';
  }
  if (sensor.halt !== null && value < sensor.halt) {
    return 'halt';
  }
  if (sensor.slowDown !== null && value < sensor.slowDown) {
    return 'slow';
  }
  return 'clear';
}

/** Keeps the history at HISTORY_MS, and leaves out a report that came twice. */
export function addSnapshot(
  history: Snapshot[],
  snapshot: Snapshot,
): Snapshot[] {
  const last = history.at(-1);
  if (last && last.readings.time === snapshot.readings.time) {
    return history;
  }
  const start = snapshot.time - HISTORY_MS;
  return [...history.filter(({ time }) => time >= start), snapshot];
}

/** Whether the readings have the counts that the layout expects. */
export function layoutMatches(
  layout: SensorLayout,
  readings: SensorReadings,
): boolean {
  return (
    readings.ping.length === layout.ping.length &&
    readings.ir.length === layout.ir.length &&
    readings.floor.length === layout.floor.length &&
    readings.buttons.length === layout.buttons.length &&
    readings.leds.length === layout.leds.length
  );
}

function analyse(
  kind: Kind,
  index: number,
  name: string,
  sensor: DistanceSensor | null,
  values: number[],
  spanMs: number,
): SensorRow {
  const value = values.at(-1) ?? 0;
  let changes = 0;
  let jumps = 0;
  for (let i = 1; i < values.length; i += 1) {
    const difference = Math.abs((values[i] ?? 0) - (values[i - 1] ?? 0));
    if (difference > 0) {
      changes += 1;
    }
    if (difference >= JUMP_CM[kind]) {
      jumps += 1;
    }
  }
  return {
    kind,
    index,
    name,
    sensor,
    value,
    level:
      kind === 'floor'
        ? value === 0
          ? 'halt'
          : 'clear'
        : levelOf(sensor, value),
    lowest: Math.min(...values),
    highest: Math.max(...values),
    changes,
    values,
    // Set below, once the others are known.
    stuck: spanMs >= STUCK_MS && changes === 0,
    jumping: jumps >= JUMPS,
    extreme: kind !== 'floor' && (value === 0 || value === 255),
  };
}

/** A row for every sensor, in the order PING, IR, cliff, floor. Empty without history. */
export function sensorRows(
  layout: SensorLayout,
  history: Snapshot[],
): SensorRow[] {
  const latest = history.at(-1);
  const first = history[0];
  if (!latest || !first) {
    return [];
  }
  const spanMs = latest.time - first.time;
  const matches = layoutMatches(layout, latest.readings);
  const series = (list: 'ping' | 'ir' | 'floor', index: number) =>
    history.map(({ readings }) => readings[list][index] ?? 0);
  const rows: SensorRow[] = [];
  latest.readings.ping.forEach((_value, index) => {
    const sensor = matches ? (layout.ping[index] ?? null) : null;
    rows.push(
      analyse(
        'ping',
        index,
        sensor?.name ?? `PING ${index + 1}`,
        sensor,
        series('ping', index),
        spanMs,
      ),
    );
  });
  const irRows: SensorRow[] = [];
  latest.readings.ir.forEach((_value, index) => {
    const sensor = matches ? (layout.ir[index] ?? null) : null;
    irRows.push(
      analyse(
        sensor?.cliff == null ? 'ir' : 'cliff',
        index,
        sensor?.name ?? `IR ${index + 1}`,
        sensor,
        series('ir', index),
        spanMs,
      ),
    );
  });
  rows.push(
    ...irRows.filter(({ kind }) => kind === 'ir'),
    ...irRows.filter(({ kind }) => kind === 'cliff'),
  );
  latest.readings.floor.forEach((_value, index) => {
    rows.push(
      analyse(
        'floor',
        index,
        (matches ? layout.floor[index] : undefined) ?? `Floor ${index + 1}`,
        null,
        series('floor', index),
        spanMs,
      ),
    );
  });
  // Stuck only means something if others of its kind changed, as an unconnected PING sensor shows.
  // A sensor with nothing in range keeps reading the highest value, which is no fault.
  for (const row of rows) {
    if (row.stuck) {
      const ofKind = rows.filter((other) => other.kind === row.kind);
      row.stuck =
        ofKind.some((other) => other.changes > 0) &&
        row.value < Math.max(...ofKind.map((other) => other.highest));
    }
  }
  return rows;
}

const unwrap = (angle: number) => Math.atan2(Math.sin(angle), Math.cos(angle));

export interface Drift {
  /** Gyro heading minus odometry heading now, in degrees. */
  difference: number;
  /** How fast the gyro turns while odometry stands still, in degrees a minute. Null while there is no long enough still stretch. */
  perMinute: number | null;
}

/** Null while either heading is unknown. */
export function gyroDrift(history: Snapshot[]): Drift | null {
  const latest = history.at(-1);
  if (!latest || latest.heading === null || latest.gyroHeading === null) {
    return null;
  }
  const difference =
    (unwrap(latest.gyroHeading - latest.heading) * 180) / Math.PI;
  // The stretch back from now in which odometry didn't turn.
  let start = history.length - 1;
  while (start > 0) {
    const earlier = history[start - 1];
    if (
      !earlier ||
      earlier.heading === null ||
      earlier.gyroHeading === null ||
      Math.abs(unwrap(earlier.heading - latest.heading)) > STILL
    ) {
      break;
    }
    start -= 1;
  }
  const first = history[start];
  const ms = first ? latest.time - first.time : 0;
  if (!first || first.gyroHeading === null || ms < DRIFT_MIN_MS) {
    return { difference, perMinute: null };
  }
  // Summed step by step, so that passing ±180° doesn't count as a turn.
  let turned = 0;
  for (let i = start + 1; i < history.length; i += 1) {
    const now = history[i]?.gyroHeading;
    const before = history[i - 1]?.gyroHeading;
    if (now != null && before != null) {
      turned += unwrap(now - before);
    }
  }
  return {
    difference,
    perMinute: (((turned * 180) / Math.PI) * 60_000) / ms,
  };
}
