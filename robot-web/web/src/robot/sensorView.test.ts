import type { SensorLayout, SensorReadings } from '@robot-web/shared';
import { describe, expect, it } from 'vitest';
import {
  addSnapshot,
  gyroDrift,
  HISTORY_MS,
  levelOf,
  sensorRows,
  type Snapshot,
} from './sensorView.ts';

const sensor = (name: string, angle: number | null, halt: number | null) => ({
  name,
  angle,
  halt,
  slowDown: halt === null ? null : halt * 4,
  cliff: null,
});

const layout: SensorLayout = {
  ping: [sensor('Front', 0, 10), sensor('Left', 90, 10)],
  ir: [
    sensor('Front', 0, 10),
    { name: 'Cliff', angle: null, halt: null, slowDown: null, cliff: 40 },
  ],
  floor: ['Floor 1'],
  buttons: ['Button 1'],
  leds: [{ name: 'LED 1', setByBoard: false }],
};

function readings(
  time: number,
  ping: number[],
  ir: number[] = [30, 10],
): SensorReadings {
  return { time, ping, ir, floor: [1], buttons: [0], leds: [0] };
}

/** One snapshot every 100 ms, as the board reports. */
function history(
  ms: number,
  make: (time: number) => Partial<Snapshot> & { readings: SensorReadings },
): Snapshot[] {
  let list: Snapshot[] = [];
  for (let time = 0; time <= ms; time += 100) {
    list = addSnapshot(list, {
      time,
      heading: 0,
      gyroHeading: 0,
      ...make(time),
    });
  }
  return list;
}

const row = (
  rows: ReturnType<typeof sensorRows>,
  kind: string,
  index: number,
) => rows.find((r) => r.kind === kind && r.index === index);

describe('levelOf', () => {
  it('follows the halt and slow-down distances', () => {
    const front = sensor('Front', 0, 10);
    expect(levelOf(front, 9)).toBe('halt');
    expect(levelOf(front, 10)).toBe('slow');
    expect(levelOf(front, 40)).toBe('clear');
  });

  it('halts when a cliff sensor sees far', () => {
    const cliff = layout.ir[1] ?? null;
    expect(levelOf(cliff, 41)).toBe('halt');
    expect(levelOf(cliff, 12)).toBe('clear');
  });

  it('never halts for a sensor that the board does not use', () => {
    expect(levelOf(sensor('Rear', 180, null), 0)).toBe('clear');
  });
});

describe('history', () => {
  it('keeps 30 s, and a report only once', () => {
    let list = history(HISTORY_MS + 5000, (time) => ({
      readings: readings(time, [50, 50]),
    }));
    expect(list[0]?.time).toBe(5000);
    const last = list.at(-1);
    if (!last) {
      throw new Error('empty');
    }
    list = addSnapshot(list, { ...last, time: last.time + 100 });
    expect(list.at(-1)).toBe(last);
  });
});

describe('sensorRows', () => {
  it('splits IR sensors into IR and cliff, and names them from the layout', () => {
    const rows = sensorRows(layout, [
      { time: 0, readings: readings(0, [50, 8]), heading: 0, gyroHeading: 0 },
    ]);
    expect(rows.map(({ kind, name }) => `${kind} ${name}`)).toEqual([
      'ping Front',
      'ping Left',
      'ir Front',
      'cliff Cliff',
      'floor Floor 1',
    ]);
    expect(row(rows, 'ping', 1)?.level).toBe('halt');
  });

  it('only numbers the sensors when the counts differ from the layout', () => {
    const rows = sensorRows(layout, [
      {
        time: 0,
        readings: readings(0, [50, 50, 50]),
        heading: 0,
        gyroHeading: 0,
      },
    ]);
    expect(rows.slice(0, 3).map(({ name }) => name)).toEqual([
      'PING 1',
      'PING 2',
      'PING 3',
    ]);
    expect(rows.every(({ sensor: s }) => s === null)).toBe(true);
  });

  it('marks a sensor that never changes while the others do as stuck', () => {
    const rows = sensorRows(
      layout,
      history(30_000, (time) => ({
        readings: readings(time, [21, 40 + ((time / 100) % 5)]),
      })),
    );
    expect(row(rows, 'ping', 0)?.stuck).toBe(true);
    expect(row(rows, 'ping', 1)?.stuck).toBe(false);
    // Nothing else of its kind changed, so it may just be still.
    expect(row(rows, 'ir', 0)?.stuck).toBe(false);
  });

  it('does not mark a sensor that reads the most there is as stuck', () => {
    const rows = sensorRows(
      layout,
      history(30_000, (time) => ({
        readings: readings(time, [255, 40 + ((time / 100) % 5)]),
      })),
    );
    expect(row(rows, 'ping', 0)?.stuck).toBe(false);
  });

  it('does not judge stuck on a short history', () => {
    const rows = sensorRows(
      layout,
      history(5000, (time) => ({
        readings: readings(time, [21, 40 + ((time / 100) % 5)]),
      })),
    );
    expect(row(rows, 'ping', 0)?.stuck).toBe(false);
  });

  it('marks a sensor that jumps by much several times', () => {
    const rows = sensorRows(
      layout,
      history(2000, (time) => ({
        readings: readings(time, [50, 50], [time % 400 ? 6 : 42, 10]),
      })),
    );
    const ir = row(rows, 'ir', 0);
    expect(ir?.jumping).toBe(true);
    expect(ir?.lowest).toBe(6);
    expect(ir?.highest).toBe(42);
    expect(ir?.changes).toBeGreaterThan(5);
    expect(row(rows, 'ping', 0)?.jumping).toBe(false);
  });

  it('marks 0 and 255', () => {
    const rows = sensorRows(layout, [
      { time: 0, readings: readings(0, [0, 255]), heading: 0, gyroHeading: 0 },
    ]);
    expect(row(rows, 'ping', 0)?.extreme).toBe(true);
    expect(row(rows, 'ping', 1)?.extreme).toBe(true);
    expect(row(rows, 'ir', 0)?.extreme).toBe(false);
  });
});

describe('gyroDrift', () => {
  it('is the gyro turn per minute while odometry stands still', () => {
    // 0.3° a second
    const list = history(20_000, (time) => ({
      readings: readings(time, [50, 50]),
      gyroHeading: ((0.3 * Math.PI) / 180) * (time / 1000),
    }));
    const drift = gyroDrift(list);
    expect(drift?.perMinute).toBeCloseTo(18, 1);
    expect(drift?.difference).toBeCloseTo(6, 1);
  });

  it('counts only from when odometry stopped turning', () => {
    const list = history(15_000, (time) => {
      const heading = time < 8000 ? time / 1000 : 8;
      return {
        readings: readings(time, [50, 50]),
        heading,
        gyroHeading: heading,
      };
    });
    expect(gyroDrift(list)?.perMinute).toBeNull();
    const longer = history(25_000, (time) => {
      const heading = time < 8000 ? time / 1000 : 8;
      return {
        readings: readings(time, [50, 50]),
        heading,
        gyroHeading: heading,
      };
    });
    expect(gyroDrift(longer)?.perMinute).toBeCloseTo(0, 3);
  });

  it('does not see a turn when the gyro passes 180°', () => {
    const list = history(20_000, (time) => {
      const angle = Math.PI - 0.01 + 0.001 * (time / 100);
      return {
        readings: readings(time, [50, 50]),
        gyroHeading: Math.atan2(Math.sin(angle), Math.cos(angle)),
      };
    });
    // 0.001 rad every 100 ms is 34.4° a minute.
    expect(gyroDrift(list)?.perMinute).toBeCloseTo(34.4, 0);
  });

  it('is unknown without headings', () => {
    expect(
      gyroDrift([
        {
          time: 0,
          readings: readings(0, [1, 1]),
          heading: null,
          gyroHeading: 0,
        },
      ]),
    ).toBeNull();
  });
});
