import { OctagonX, Play, TriangleAlert } from 'lucide-react';
import { cn } from 'cn';
import { Button } from '@/components/ui/button';
import { stopView } from '@/robot/stopView';
import { sendCommand, useRobot } from '@/robot/useRobot';

/**
 * STOP never moves and never turns into Resume,
 * so that pressing it several times in a hurry can't release the robot.
 * Everything else appears above it.
 */
export function StopControls() {
  const stop = () => void sendCommand({ type: 'stop' });
  const { connected, state, pending, problem } = useRobot();
  const view = stopView({ connected, state, pending });
  const alarming = view.tone === 'warning' || view.tone === 'danger';

  return (
    <section aria-label="Emergency stop" className="flex flex-col gap-2">
      <div role="status" className="flex flex-col gap-2 empty:hidden">
        {view.message && (
          <div
            className={cn(
              'flex min-h-12 items-center gap-2 rounded-lg border px-3 py-1.5 text-sm font-medium',
              view.tone === 'warning' && 'border-warning/50 text-warning',
              view.tone === 'danger' &&
                'border-destructive bg-destructive/25 text-foreground',
              view.tone === 'stopped' && 'bg-secondary',
            )}
          >
            {alarming && <TriangleAlert className="size-5 shrink-0" />}
            <span className="grow">{view.message}</span>
            {view.canResume && (
              <Button
                variant="outline"
                size="lg"
                onClick={() => void sendCommand({ type: 'resume' })}
              >
                <Play /> Resume
              </Button>
            )}
          </div>
        )}
        {problem && <p className="px-1 text-sm text-warning">{problem.text}</p>}
      </div>
      <Button
        className="h-16 touch-manipulation w-full gap-3 rounded-xl bg-destructive text-xl font-bold tracking-wide text-destructive-foreground hover:bg-destructive/90 active:brightness-125 dark:bg-destructive [&_svg]:size-7!"
        disabled={!view.canStop}
        // A second finger never makes a click, and the first may be on the joystick.
        // The click is for keyboards and screen readers. An extra stop does no harm.
        onPointerDown={stop}
        onClick={stop}
      >
        <OctagonX /> STOP
      </Button>
    </section>
  );
}
