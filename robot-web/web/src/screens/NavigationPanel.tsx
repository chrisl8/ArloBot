import { useState } from 'react';
import { isNavigating, type MapWaypoints, type Pose } from '@robot-web/shared';
import { MapPin, Navigation, X } from 'lucide-react';
import { Button } from '@/components/ui/button';
import { navigationText } from '@/robot/mapView';
import { sendMapCommand, useMap } from '@/robot/useMap';
import { useRobot } from '@/robot/useRobot';
import { WaypointsPanel } from './WaypointsPanel';

/** Go, Cancel, and what came of it. */
export function NavigationPanel({
  canGo,
  marker,
  setMarker,
  waypoints,
}: {
  canGo: boolean;
  marker: Pose | null;
  setMarker: (marker: Pose | null) => void;
  waypoints: MapWaypoints | null;
}) {
  const state = useRobot((robot) => robot.state);
  const pending = useMap((map) => map.pending);
  const navigation = state?.navigation ?? null;
  const [open, setOpen] = useState(false);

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

  const go = async (goal: Pose) => {
    if (
      state &&
      (await sendMapCommand({ type: 'navigate', goal, stateTime: state.time }))
    ) {
      setMarker(null);
      setOpen(false);
    }
  };
  return (
    <div className="flex flex-col gap-3">
      <div className="flex min-h-12 items-center gap-2">
        <Button
          variant="outline"
          className="size-12 shrink-0"
          aria-label="Waypoints"
          aria-expanded={open}
          onClick={() => setOpen(!open)}
        >
          <MapPin />
        </Button>
        {marker ? (
          <>
            <p className="grow text-muted-foreground">
              Drag the arrow to choose the direction
            </p>
            <Button
              size="lg"
              className="h-12"
              variant="outline"
              onClick={() => setMarker(null)}
            >
              Clear
            </Button>
            <Button
              size="lg"
              className="h-12 min-w-20"
              disabled={!canGo || pending}
              onClick={() => void go(marker)}
            >
              <Navigation /> Go
            </Button>
          </>
        ) : (
          <div>
            {navigation && <p role="status">{navigationText(navigation)}</p>}
            <p className="text-muted-foreground">
              Tap the map or choose a waypoint to go there
            </p>
          </div>
        )}
      </div>
      {open && (
        <WaypointsPanel
          waypoints={waypoints}
          marker={marker}
          position={state?.position ?? null}
          choose={setMarker}
          close={() => setOpen(false)}
        />
      )}
    </div>
  );
}
