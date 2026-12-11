import { useEffect, useState } from 'react';
import {
  simulatorControlsSchema,
  type SimulatorControls,
} from '@robot-web/shared';
import { Card, CardContent, CardHeader, CardTitle } from '@/components/ui/card';
import { Switch } from '@/components/ui/switch';

const labels: Record<keyof SimulatorControls, string> = {
  driving: 'Joystick held forward',
  navigating: 'Navigating to a goal',
  ros: 'ROS running',
  slowStart: 'ROS starts slowly',
  failStart: 'ROS fails to start',
  silent: 'Robot stops answering',
  ignoreStop: 'Robot ignores STOP',
  navigationSilent: 'Nav2 stops answering',
  noPath: 'Nav2 finds no way',
  batteryLow: 'Battery low',
  obstacle: 'Obstacle ahead',
  lidarSilent: 'Lidar stops',
  failSave: 'Saving a map fails',
  failLoad: 'Loading a map fails',
  stuckSensor: 'PING 4 stuck at 21 cm',
  noisySensor: 'IR 2 jumps around',
  buttonHeld: 'Button 1 held',
  gyroDrift: 'Gyro drifts',
};
const names = Object.keys(labels) as (keyof SimulatorControls)[];

async function request(init?: RequestInit): Promise<SimulatorControls> {
  const response = await fetch('/simulator', init);
  return simulatorControlsSchema.parse(await response.json());
}

/** Operates the simulated robot. It is never shown for the real one. */
export function SimulatorPanel() {
  const [controls, setControls] = useState<SimulatorControls | null>(null);

  useEffect(() => {
    const refresh = () => {
      request().then(setControls, () => setControls(null));
    };
    refresh();
    // The robot changes some of these itself, such as when a goal is cancelled.
    const timer = setInterval(refresh, 1000);
    return () => clearInterval(timer);
  }, []);

  const change = (name: keyof SimulatorControls, value: boolean) => {
    request({
      method: 'POST',
      headers: { 'content-type': 'application/json' },
      body: JSON.stringify({ [name]: value }),
    }).then(setControls, () => setControls(null));
  };

  return (
    <Card className="gap-3 border-primary/40 py-4">
      <CardHeader className="px-4">
        <CardTitle>
          <h2>Simulated robot</h2>
        </CardTitle>
      </CardHeader>
      <CardContent className="divide-y px-4 text-sm">
        {names.map((name) => (
          <label
            key={name}
            className="flex min-h-11 items-center justify-between gap-4"
          >
            {labels[name]}
            <Switch
              checked={controls?.[name] ?? false}
              disabled={!controls}
              onCheckedChange={(value) => change(name, value)}
            />
          </label>
        ))}
      </CardContent>
    </Card>
  );
}
