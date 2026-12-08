import { useState } from 'react';
import { speedLevels, type SpeedLevel } from '@robot-web/shared';
import { TriangleAlert } from 'lucide-react';
import { Button } from '@/components/ui/button';
import { driveView } from '@/robot/driveView';
import { useRobot } from '@/robot/useRobot';
import { Joystick } from './Joystick';
import { StartRos } from './RosCard';

export function Drive() {
  const { connected, state, driveProblem } = useRobot();
  const [level, setLevel] = useState<SpeedLevel>(speedLevels[0]);
  const { canDrive, reasons } = driveView(connected, state);
  const messages =
    canDrive && driveProblem ? [driveProblem, ...reasons] : reasons;
  const speed = state?.speed;

  return (
    <div className="mx-auto flex min-h-full max-w-md flex-col items-center justify-between gap-4">
      <h1 className="sr-only">Drive</h1>
      <div className="flex w-full items-start justify-between gap-4">
        <div className="flex min-h-12 flex-col items-start gap-2 text-sm">
          <ul aria-label="Why the robot may not move">
            {messages.map((message) => (
              <li
                key={message}
                className="flex items-center gap-2 text-warning"
              >
                <TriangleAlert className="size-4 shrink-0" />
                {message}
              </li>
            ))}
          </ul>
          <StartRos />
        </div>
        <p
          aria-label="Speed"
          className="text-2xl font-semibold whitespace-nowrap tabular-nums"
        >
          {speed ? speed.linear.toFixed(2) : '–'}{' '}
          <span className="text-sm font-normal text-muted-foreground">m/s</span>
        </p>
      </div>
      <Joystick max={level} disabled={!canDrive} />
      <div
        role="group"
        aria-label="Maximum speed"
        className="grid w-full grid-cols-3 gap-2"
      >
        {speedLevels.map((option) => (
          <Button
            key={option.name}
            size="lg"
            className="h-12"
            variant={option.name === level.name ? 'default' : 'outline'}
            aria-pressed={option.name === level.name}
            onClick={() => setLevel(option)}
          >
            {option.name}
          </Button>
        ))}
      </div>
    </div>
  );
}
