import { PowerOff } from 'lucide-react';
import { useState } from 'react';
import { ConfirmButton } from '@/components/ConfirmButton';
import { Card, CardContent, CardHeader, CardTitle } from '@/components/ui/card';
import { request, useRobot } from '@/robot/useRobot';

type Progress =
  | { step: 'idle' | 'sending' }
  | { step: 'done'; warning: string | null }
  | { step: 'failed'; reason: string };

/** Turns the robot's computer off, so that its power can be cut without harm. */
export function PowerCard() {
  const connected = useRobot((robot) => robot.connected);
  const [progress, setProgress] = useState<Progress>({ step: 'idle' });

  async function shutDown() {
    setProgress({ step: 'sending' });
    const reply = await request({ type: 'shutDown' });
    setProgress(
      reply.ok
        ? { step: 'done', warning: reply.warning ?? null }
        : { step: 'failed', reason: reply.reason },
    );
  }

  return (
    <Card className="gap-3 py-4" role="region" aria-label="Power">
      <CardHeader className="px-4">
        <CardTitle>
          <h2>Power</h2>
        </CardTitle>
      </CardHeader>
      <CardContent className="flex flex-col items-start gap-3 px-4 text-sm">
        {progress.step === 'done' ? (
          <>
            {progress.warning && (
              <p className="text-warning">{progress.warning}</p>
            )}
            <p className="font-medium">
              Shutting down. Switch the power off once the Pi&rsquo;s green
              light has stopped flashing, about 20 seconds after this page loses
              its connection.
            </p>
          </>
        ) : (
          <>
            <p>
              Shut the robot&rsquo;s computer down before switching its power
              off, so that nothing on its memory card is lost.
            </p>
            {progress.step === 'failed' && (
              <p className="text-warning">{progress.reason}</p>
            )}
            <ConfirmButton
              about="shutting down"
              question="This presses STOP and stops ROS. To start the robot again, switch its power off and on."
              confirm="Yes, shut down"
              disabled={!connected || progress.step === 'sending'}
              onConfirm={() => void shutDown()}
            >
              <PowerOff /> Shut down
            </ConfirmButton>
          </>
        )}
      </CardContent>
    </Card>
  );
}
