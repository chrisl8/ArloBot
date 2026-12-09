import { isNavigating, type Pose } from '@robot-web/shared';
import { Navigation, X } from 'lucide-react';
import { Button } from '@/components/ui/button';
import { navigationText } from '@/robot/mapView';
import { sendMapCommand, useMap } from '@/robot/useMap';
import { useRobot } from '@/robot/useRobot';

/** Go, Cancel, and what came of it. */
export function NavigationPanel({
  canGo,
  marker,
  clearMarker,
}: {
  canGo: boolean;
  marker: Pose | null;
  clearMarker: () => void;
}) {
  const state = useRobot((robot) => robot.state);
  const pending = useMap((map) => map.pending);
  const navigation = state?.navigation ?? null;

  if (isNavigating(navigation)) {
    return (
      <div className="flex min-h-12 items-center justify-between gap-3">
        <p role="status">{navigation && navigationText(navigation)}</p>
        <Button
          size="lg"
          className="h-12"
          variant="outline"
          onClick={() => void sendMapCommand({ type: 'cancelNavigation' })}
        >
          <X /> Cancel
        </Button>
      </div>
    );
  }

  if (!marker) {
    return (
      <div className="flex min-h-12 flex-col justify-center">
        {navigation && <p role="status">{navigationText(navigation)}</p>}
        <p className="text-muted-foreground">
          Tap the map to choose where to go
        </p>
      </div>
    );
  }

  const go = async () => {
    if (
      state &&
      (await sendMapCommand({
        type: 'navigate',
        goal: marker,
        stateTime: state.time,
      }))
    ) {
      clearMarker();
    }
  };
  return (
    <div className="flex min-h-12 items-center gap-2">
      <p className="grow text-muted-foreground">
        Drag the arrow to choose the direction
      </p>
      <Button
        size="lg"
        className="h-12"
        variant="outline"
        onClick={clearMarker}
      >
        Clear
      </Button>
      <Button
        size="lg"
        className="h-12 min-w-20"
        disabled={!canGo || pending}
        onClick={() => void go()}
      >
        <Navigation /> Go
      </Button>
    </div>
  );
}
