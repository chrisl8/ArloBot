import { useEffect, useMemo, useState } from 'react';
import type {
  ArloStatus,
  IgnoredSensors,
  SensorReport,
} from '@robot-web/shared';
import { cn } from 'cn';
import { Card, CardContent, CardHeader, CardTitle } from '@/components/ui/card';
import { Switch } from '@/components/ui/switch';
import {
  gyroDrift,
  layoutMatches,
  sensorRows,
  type Kind,
  type Level,
  type SensorRow,
  type Snapshot,
} from '@/robot/sensorView';
import { setLed, useSensors, useWatchSensors } from '@/robot/useSensors';
import { useRobot } from '@/robot/useRobot';
import { DiagnosticsTabs } from './DiagnosticsTabs';
import { levelStroke, SensorTopView, type RayKey } from './SensorTopView';

/** A button lights up this long after a press. */
const LIT_MS = 1000;

const levelText: Record<Level, string> = {
  clear: '',
  slow: 'text-warning',
  halt: 'text-destructive',
};

const tableTitles: Record<Kind, string> = {
  ping: 'PING sensors (ultrasonic)',
  ir: 'IR sensors',
  cliff: 'Cliff sensors (IR, looking at the floor)',
  floor: 'Floor sensors',
};

const UNKNOWN = 'Unknown: the robot is not reporting this.';

function Section({
  title,
  children,
  className,
}: {
  title: string;
  children: React.ReactNode;
  className?: string;
}) {
  return (
    <Card className={cn('gap-3 py-4', className)}>
      <CardHeader className="px-4">
        <CardTitle>
          <h2>{title}</h2>
        </CardTitle>
      </CardHeader>
      <CardContent className="px-4 text-sm">{children}</CardContent>
    </Card>
  );
}

function Fact({
  name,
  value,
  alert,
}: {
  name: string;
  value: string;
  alert?: boolean;
}) {
  return (
    <div className="flex justify-between gap-4 py-1.5">
      <dt className="text-muted-foreground">{name}</dt>
      <dd className={cn('font-medium tabular-nums', alert && 'text-warning')}>
        {value}
      </dd>
    </div>
  );
}

function ignoredText(ignored: IgnoredSensors | null): string {
  if (!ignored) {
    return 'Unknown';
  }
  const names = [
    ignored.proximity && 'all PING and IR',
    ignored.ir && 'IR',
    ignored.cliff && 'cliff',
    ignored.floor && 'floor',
  ].filter(Boolean);
  return names.length > 0 ? names.join(', ') : 'Nothing';
}

function Safety({
  status,
  ignored,
}: {
  status: ArloStatus | null;
  ignored: IgnoredSensors | null;
}) {
  const yesNo = (value: boolean) => (value ? 'Yes' : 'No');
  return (
    <Section title="What the board decides" className="lg:col-span-2">
      {status ? (
        <dl className="grid gap-x-8 sm:grid-cols-2">
          <Fact
            name="Safe to go forward"
            value={yesNo(status.safe_to_proceed)}
            alert={!status.safe_to_proceed}
          />
          <Fact
            name="Safe to reverse"
            value={yesNo(status.safe_to_recede)}
            alert={!status.safe_to_recede}
          />
          <Fact
            name="Forward speed limit"
            value={String(status.abd_speed_limit)}
          />
          <Fact
            name="Reverse speed limit"
            value={String(status.abd_reverse_speed_limit)}
          />
          <Fact name="Cliff" value={yesNo(status.cliff)} alert={status.cliff} />
          <Fact
            name="Floor obstacle"
            value={yesNo(status.floor_obstacle)}
            alert={status.floor_obstacle}
          />
          <Fact
            name="Escaping"
            value={yesNo(status.escaping)}
            alert={status.escaping}
          />
          <Fact
            name="Sensors ROS tells it to ignore"
            value={ignoredText(ignored)}
            alert={
              !!ignored &&
              (ignored.proximity ||
                ignored.ir ||
                ignored.cliff ||
                ignored.floor)
            }
          />
          {ignored?.pluggedIn && (
            <Fact
              name="Plugged in, so it won't move"
              value="Yes"
              alert={true}
            />
          )}
        </dl>
      ) : (
        <p className="text-muted-foreground">{UNKNOWN}</p>
      )}
    </Section>
  );
}

function Sparkline({ values, level }: { values: number[]; level: Level }) {
  const width = 80;
  const height = 20;
  const highest = Math.max(1, ...values);
  const points = values
    .map((value, index) => {
      const x = values.length > 1 ? (index / (values.length - 1)) * width : 0;
      const y = height - 1 - (value / highest) * (height - 2);
      return `${x.toFixed(1)},${y.toFixed(1)}`;
    })
    .join(' ');
  return (
    <svg width={width} height={height} aria-hidden="true" className="block">
      <polyline
        points={points}
        fill="none"
        strokeWidth={1.5}
        className={level === 'clear' ? 'stroke-primary' : levelStroke[level]}
      />
    </svg>
  );
}

function Marks({ row }: { row: SensorRow }) {
  const marks = [
    row.stuck && 'Stuck',
    row.jumping && 'Jumping',
    row.extreme && `Reads ${row.value}`,
  ].filter((mark): mark is string => !!mark);
  return (
    <div className="flex flex-wrap gap-1">
      {marks.map((mark) => (
        <span
          key={mark}
          className="rounded bg-warning/15 px-1.5 py-0.5 text-xs font-medium text-warning"
        >
          {mark}
        </span>
      ))}
    </div>
  );
}

function SensorTable({
  kind,
  rows,
  selected,
  onSelect,
}: {
  kind: Kind;
  rows: SensorRow[];
  selected: RayKey | null;
  onSelect: (key: RayKey) => void;
}) {
  const limits = kind === 'ping' || kind === 'ir';
  return (
    <Section title={tableTitles[kind]} className="lg:col-span-2">
      <div className="-mx-4 overflow-x-auto px-4">
        <table className="w-full text-left whitespace-nowrap tabular-nums">
          <thead className="text-xs text-muted-foreground">
            <tr>
              <th className="py-1 pr-2 font-medium">#</th>
              <th className="py-1 pr-2 font-medium">Name</th>
              <th className="py-1 pr-2 text-right font-medium">Now</th>
              <th className="py-1 pr-2 text-right font-medium">Low</th>
              <th className="py-1 pr-2 text-right font-medium">High</th>
              {limits && (
                <th className="py-1 pr-2 text-right font-medium">
                  Slow / halt
                </th>
              )}
              {kind === 'cliff' && (
                <th className="py-1 pr-2 text-right font-medium">Halt above</th>
              )}
              <th className="py-1 pr-2 font-medium">Last 30 s</th>
              <th className="py-1 pr-2 text-right font-medium">Changes</th>
              <th className="py-1 font-medium">Marks</th>
            </tr>
          </thead>
          <tbody>
            {rows.map((row) => {
              const isSelected =
                selected?.kind === row.kind && selected.index === row.index;
              return (
                <tr
                  key={row.index}
                  id={`sensor-${row.kind}-${row.index}`}
                  aria-selected={isSelected}
                  onClick={() => onSelect(row)}
                  className={cn(
                    'cursor-pointer border-t',
                    isSelected && 'bg-accent',
                  )}
                >
                  <td className="py-1.5 pr-2 text-muted-foreground">
                    {row.index + 1}
                  </td>
                  <td className="py-1.5 pr-2 whitespace-nowrap">{row.name}</td>
                  <td
                    className={cn(
                      'py-1.5 pr-2 text-right font-medium',
                      levelText[row.level],
                    )}
                  >
                    {row.value}
                  </td>
                  <td className="py-1.5 pr-2 text-right">{row.lowest}</td>
                  <td className="py-1.5 pr-2 text-right">{row.highest}</td>
                  {limits && (
                    <td className="py-1.5 pr-2 text-right text-muted-foreground">
                      {row.sensor?.slowDown == null && row.sensor?.halt == null
                        ? 'Not used'
                        : `${row.sensor.slowDown ?? '–'} / ${row.sensor.halt ?? '–'}`}
                    </td>
                  )}
                  {kind === 'cliff' && (
                    <td className="py-1.5 pr-2 text-right text-muted-foreground">
                      {row.sensor?.cliff ?? '–'}
                    </td>
                  )}
                  <td className="py-1.5 pr-2">
                    <Sparkline values={row.values} level={row.level} />
                  </td>
                  <td className="py-1.5 pr-2 text-right">{row.changes}</td>
                  <td className="py-1.5">
                    <Marks row={row} />
                  </td>
                </tr>
              );
            })}
          </tbody>
        </table>
      </div>
      {kind === 'floor' && (
        <p className="mt-2 text-xs text-muted-foreground">
          0 means an obstacle, and the board won't go forward.
        </p>
      )}
    </Section>
  );
}

function Gyro({ history }: { history: Snapshot[] }) {
  const drift = gyroDrift(history);
  const latest = history.at(-1);
  const degrees = (radians: number | null | undefined) =>
    radians == null ? 'Unknown' : `${((radians * 180) / Math.PI).toFixed(1)}°`;
  return (
    <Section title="Gyro">
      <dl className="divide-y">
        <Fact name="Odometry heading" value={degrees(latest?.heading)} />
        <Fact name="Gyro heading" value={degrees(latest?.gyroHeading)} />
        <Fact
          name="Difference"
          value={drift ? `${drift.difference.toFixed(1)}°` : 'Unknown'}
        />
        <Fact
          name="Drift while standing still"
          value={
            drift?.perMinute == null
              ? 'Waiting for 10 s standing still'
              : `${drift.perMinute.toFixed(2)}°/min`
          }
          alert={drift?.perMinute != null && Math.abs(drift.perMinute) >= 1}
        />
      </dl>
    </Section>
  );
}

function useNow(intervalMs: number): number {
  const [now, setNow] = useState(Date.now);
  useEffect(() => {
    const timer = setInterval(() => setNow(Date.now()), intervalMs);
    return () => clearInterval(timer);
  }, [intervalMs]);
  return now;
}

function Buttons({
  report,
  lastPressed,
}: {
  report: SensorReport;
  lastPressed: (number | null)[];
}) {
  const now = useNow(250);
  return (
    <Section title="Buttons">
      <ul className="grid grid-cols-2 gap-2">
        {report.layout.buttons.map((name, button) => {
          const pressed = lastPressed[button] ?? null;
          const lit = pressed !== null && now - pressed < LIT_MS;
          return (
            <li
              key={name}
              data-pressed={lit}
              className={cn(
                'rounded-lg border p-3 transition-colors',
                lit && 'border-primary bg-primary text-primary-foreground',
              )}
            >
              <div className="font-medium">{name}</div>
              <div
                className={cn(
                  'text-xs',
                  lit ? 'text-primary-foreground' : 'text-muted-foreground',
                )}
              >
                {pressed === null
                  ? 'Not pressed yet'
                  : `Pressed ${Math.round((now - pressed) / 1000)} s ago`}
                {' · '}
                {report.presses[button] ?? 0} presses
              </div>
            </li>
          );
        })}
      </ul>
    </Section>
  );
}

function Leds({ report }: { report: SensorReport }) {
  const pendingLed = useSensors((sensors) => sensors.pendingLed);
  const problem = useSensors((sensors) => sensors.problem);
  const leds = report.readings?.leds;
  return (
    <Section title="LEDs">
      <ul className="divide-y">
        {report.layout.leds.map(({ name, setByBoard }, led) => {
          const on = leds?.[led];
          return (
            <li
              key={name}
              className="flex items-center justify-between gap-4 py-2"
            >
              <span className="flex items-center gap-2">
                <span
                  aria-hidden="true"
                  className={cn(
                    'size-3 rounded-full border',
                    on === 1 && 'border-primary bg-primary',
                  )}
                />
                <span>
                  {name}
                  {setByBoard && (
                    <span className="block text-xs text-muted-foreground">
                      The board sets it
                    </span>
                  )}
                </span>
              </span>
              {setByBoard ? (
                <span className="text-muted-foreground">
                  {on === undefined ? 'Unknown' : on === 1 ? 'On' : 'Off'}
                </span>
              ) : (
                <Switch
                  aria-label={name}
                  checked={on === 1}
                  disabled={on === undefined || pendingLed !== null}
                  onCheckedChange={(checked) => void setLed(led, checked)}
                />
              )}
            </li>
          );
        })}
      </ul>
      {problem && <p className="mt-2 text-warning">{problem}</p>}
    </Section>
  );
}

export function Sensors() {
  useWatchSensors();
  const report = useSensors((sensors) => sensors.report);
  const history = useSensors((sensors) => sensors.history);
  const lastPressed = useSensors((sensors) => sensors.lastPressed);
  const status = useRobot((robot) => robot.state?.status ?? null);
  const [selected, setSelected] = useState<RayKey | null>(null);

  const readings = report?.readings ?? null;
  const rows = useMemo(
    () => (report && readings ? sensorRows(report.layout, history) : []),
    [report, readings, history],
  );
  const select = (key: RayKey) => {
    const same = selected?.kind === key.kind && selected.index === key.index;
    setSelected(same ? null : { kind: key.kind, index: key.index });
    if (!same) {
      document
        .getElementById(`sensor-${key.kind}-${key.index}`)
        ?.scrollIntoView({ block: 'nearest', behavior: 'smooth' });
    }
  };
  const kinds = (['ping', 'ir', 'cliff', 'floor'] as const).filter((kind) =>
    rows.some((row) => row.kind === kind),
  );

  return (
    <div className="mx-auto flex max-w-5xl flex-col gap-4">
      <h1 className="text-xl font-semibold">Diagnostics</h1>
      <DiagnosticsTabs />
      <div className="grid grid-cols-[minmax(0,1fr)] items-start gap-4 lg:grid-cols-2">
        <Safety status={status} ignored={report?.ignored ?? null} />
        {!report || !readings ? (
          <Section title="Sensors" className="lg:col-span-2">
            <p className="text-muted-foreground">
              {report ? UNKNOWN : 'Waiting for the server.'}
            </p>
          </Section>
        ) : (
          <>
            {!layoutMatches(report.layout, readings) && (
              <p className="rounded-lg border border-warning p-3 text-sm text-warning lg:col-span-2">
                The board reports a different number of sensors than robot-web's
                layout has, so the sensors are only numbered. Update
                server/src/robot/sensorLayout.ts.
              </p>
            )}
            <Section title="From above">
              <SensorTopView
                rows={rows}
                nearest={status?.min_distance_sensor ?? null}
                selected={selected}
                onSelect={select}
              />
              <p className="mt-2 text-xs text-muted-foreground">
                Thick rays are PING sensors, thin ones IR. Amber is below the
                slow-down distance and red below halt, which the ticks mark. The
                outlined ray is the one the board names as nearest. Tap a ray to
                find its row.
              </p>
            </Section>
            <div className="flex min-w-0 flex-col gap-4">
              <Gyro history={history} />
              <Buttons report={report} lastPressed={lastPressed} />
              <Leds report={report} />
            </div>
            {kinds.map((kind) => (
              <SensorTable
                key={kind}
                kind={kind}
                rows={rows.filter((row) => row.kind === kind)}
                selected={selected}
                onSelect={select}
              />
            ))}
            <p className="text-xs text-muted-foreground lg:col-span-2">
              Readings are in cm. The limits are compiled into the board from
              ~/.arlobot/per_robot_settings_for_propeller_c_code.h, and
              robot-web has a copy in server/src/robot/sensorLayout.ts, which
              must match it. Sensors are numbered from 1 here, and from 0 in the
              firmware.
            </p>
          </>
        )}
      </div>
    </div>
  );
}
