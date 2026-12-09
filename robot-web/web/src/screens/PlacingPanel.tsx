import type { Pose } from '@robot-web/shared';
import { Check } from 'lucide-react';
import { Button } from '@/components/ui/button';
import { sendMapCommand, useMap } from '@/robot/useMap';

/** For showing the robot where it is. */
export function PlacingPanel({
  place,
  close,
}: {
  place: Pose;
  close: () => void;
}) {
  const pending = useMap((map) => map.pending);
  const confirm = async () => {
    if (await sendMapCommand({ type: 'setPosition', position: place })) {
      close();
    }
  };
  return (
    <div className="flex flex-col gap-3">
      <p>
        Tap or drag to where the robot is, then turn the arrow until the lidar
        points line up with the walls.
      </p>
      <div className="flex gap-2">
        <Button size="lg" className="h-12" variant="outline" onClick={close}>
          Cancel
        </Button>
        <Button
          size="lg"
          className="h-12 grow"
          disabled={pending}
          onClick={() => void confirm()}
        >
          <Check /> The robot is here
        </Button>
      </div>
    </div>
  );
}
