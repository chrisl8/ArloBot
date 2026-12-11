import type { ArloStatus } from '@robot-web/shared';
import { cn } from 'cn';
import { Card, CardContent, CardHeader, CardTitle } from '@/components/ui/card';
import { useRobot } from '@/robot/useRobot';
import { DiagnosticsTabs } from './DiagnosticsTabs';
import { PowerCard } from './PowerCard';
import { RosCard } from './RosCard';
import { SimulatorPanel } from './SimulatorPanel';

interface Reading {
  name: string;
  value: string;
  alert?: boolean;
}

const yesNo = (value: boolean) => (value ? 'Yes' : 'No');

const motorReadings = (status: ArloStatus): Reading[] => [
  {
    name: 'Battery',
    value: `${status.robot_battery_level.toFixed(2)} V`,
    alert: status.robot_battery_low,
  },
  {
    name: 'Left motor power',
    value: status.left_motor_power ? 'On' : 'Off',
    alert: !status.left_motor_power,
  },
  {
    name: 'Right motor power',
    value: status.right_motor_power ? 'On' : 'Off',
    alert: !status.right_motor_power,
  },
  { name: 'Heading', value: status.heading.toFixed(2) },
  { name: 'Gyro heading', value: status.gyro_heading.toFixed(2) },
];

const safetyReadings = (status: ArloStatus): Reading[] => [
  {
    name: 'Safe to go forward',
    value: yesNo(status.safe_to_proceed),
    alert: !status.safe_to_proceed,
  },
  {
    name: 'Safe to reverse',
    value: yesNo(status.safe_to_recede),
    alert: !status.safe_to_recede,
  },
  {
    name: 'Escaping an obstacle',
    value: yesNo(status.escaping),
    alert: status.escaping,
  },
  { name: 'Cliff', value: yesNo(status.cliff), alert: status.cliff },
  {
    name: 'Floor obstacle',
    value: yesNo(status.floor_obstacle),
    alert: status.floor_obstacle,
  },
  { name: 'Nearest sensor', value: String(status.min_distance_sensor) },
  { name: 'Forward speed limit', value: String(status.abd_speed_limit) },
  {
    name: 'Reverse speed limit',
    value: String(status.abd_reverse_speed_limit),
  },
];

function Readings({
  title,
  readings,
}: {
  title: string;
  readings: Reading[] | null;
}) {
  return (
    <Card className="gap-3 py-4">
      <CardHeader className="px-4">
        <CardTitle>
          <h2>{title}</h2>
        </CardTitle>
      </CardHeader>
      <CardContent className="px-4">
        {readings ? (
          <dl className="divide-y text-sm">
            {readings.map(({ name, value, alert }) => (
              <div key={name} className="flex justify-between gap-4 py-2">
                <dt className="text-muted-foreground">{name}</dt>
                <dd
                  className={cn(
                    'font-medium tabular-nums',
                    alert && 'text-warning',
                  )}
                >
                  {value}
                </dd>
              </div>
            ))}
          </dl>
        ) : (
          <p className="text-sm text-muted-foreground">
            Unknown: the robot is not reporting this.
          </p>
        )}
      </CardContent>
    </Card>
  );
}

export function Diagnostics() {
  const state = useRobot((robot) => robot.state);
  const status = state?.status;
  const speed = state?.speed;

  return (
    <div className="mx-auto flex max-w-5xl flex-col gap-4">
      <h1 className="text-xl font-semibold">Diagnostics</h1>
      <DiagnosticsTabs />
      <div className="grid items-start gap-4 lg:grid-cols-2">
        <RosCard />
        <Readings
          title="Movement"
          readings={
            speed
              ? [
                  { name: 'Speed', value: `${speed.linear.toFixed(2)} m/s` },
                  {
                    name: 'Turning',
                    value: `${speed.angular.toFixed(2)} rad/s`,
                  },
                ]
              : null
          }
        />
        <Readings
          title="Power and heading"
          readings={status ? motorReadings(status) : null}
        />
        <Readings
          title="Safety"
          readings={status ? safetyReadings(status) : null}
        />
        <PowerCard />
        {state?.simulated && <SimulatorPanel />}
      </div>
    </div>
  );
}
