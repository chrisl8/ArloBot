import { Power } from 'lucide-react';
import { ConfirmButton } from '@/components/ConfirmButton';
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

function StopRos() {
  const rosPending = useRobot((robot) => robot.rosPending);
  return (
    <ConfirmButton
      about="stopping ROS"
      question="This also presses STOP. A map that is not saved will be lost."
      confirm="Yes, stop ROS"
      disabled={rosPending}
      onConfirm={() => void sendRosCommand('stopRos')}
    >
      <Power /> Stop ROS
    </ConfirmButton>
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
