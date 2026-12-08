import { useState } from 'react';
import { Power } from 'lucide-react';
import { Button } from '@/components/ui/button';
import { Card, CardContent, CardHeader, CardTitle } from '@/components/ui/card';
import { rosView } from '@/robot/rosView';
import { sendRosCommand, useRobot } from '@/robot/useRobot';

/** Only there when ROS can be started, or when that went wrong. */
export function StartRos() {
  const { state, rosPending, rosProblem } = useRobot();
  return (
    <>
      {rosProblem && <p className="text-warning">{rosProblem}</p>}
      {state && rosView(state).canStart && (
        <Button
          size="lg"
          className="h-12"
          disabled={rosPending}
          onClick={() => void sendRosCommand('startRos')}
        >
          <Power /> Start ROS
        </Button>
      )}
    </>
  );
}

/** Asks first. This is not a dialog, because that would cover STOP. */
function StopRos() {
  const rosPending = useRobot((robot) => robot.rosPending);
  const [asking, setAsking] = useState(false);

  if (!asking) {
    return (
      <Button
        size="lg"
        className="h-12"
        variant="outline"
        disabled={rosPending}
        onClick={() => setAsking(true)}
      >
        <Power /> Stop ROS
      </Button>
    );
  }
  return (
    <div
      role="group"
      aria-label="Confirm stopping ROS"
      className="flex flex-col gap-3"
    >
      <p>This also presses STOP. A map that is not saved will be lost.</p>
      {/* Cancel is where Stop ROS was, so that a double tap does nothing. */}
      <div className="flex gap-2">
        <Button
          size="lg"
          className="h-12"
          variant="outline"
          onClick={() => setAsking(false)}
        >
          Cancel
        </Button>
        <Button
          size="lg"
          className="h-12"
          variant="destructive"
          onClick={() => {
            setAsking(false);
            void sendRosCommand('stopRos');
          }}
        >
          Yes, stop ROS
        </Button>
      </div>
    </div>
  );
}

export function RosCard() {
  const state = useRobot((robot) => robot.state);
  const view = state && rosView(state);

  return (
    <Card className="gap-3 py-4" role="region" aria-label="ROS">
      <CardHeader className="px-4">
        <CardTitle>
          <h2>ROS</h2>
        </CardTitle>
      </CardHeader>
      <CardContent className="flex flex-col items-start gap-3 px-4 text-sm">
        <p>{view?.text ?? 'Unknown'}</p>
        {state?.ros.status === 'failed' && (
          <pre
            aria-label="End of the ROS log"
            className="max-h-64 w-full overflow-auto rounded-md bg-muted p-3 text-xs whitespace-pre-wrap wrap-anywhere"
          >
            {state.ros.log.join('\n') || 'The log is empty'}
          </pre>
        )}
        <StartRos />
        {view?.canStop && <StopRos />}
      </CardContent>
    </Card>
  );
}
