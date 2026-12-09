import { useState } from 'react';
import { isNavigating, type Pose } from '@robot-web/shared';
import { TriangleAlert } from 'lucide-react';
import type { Point } from '@/robot/mapGeometry';
import { mapView } from '@/robot/mapView';
import { useMap, useWatchMap } from '@/robot/useMap';
import { useRobot } from '@/robot/useRobot';
import { MapCanvas } from './MapCanvas';
import { NavigationPanel } from './NavigationPanel';
import { StartRos } from './RosCard';

const toDegrees = (radians: number) => Math.round((radians * 180) / Math.PI);

export function Map() {
  useWatchMap();
  const { connected, state } = useRobot();
  const { map, scan, path, problem } = useMap();
  const [marker, setMarker] = useState<Pose | null>(null);
  const { canGo, messages } = mapView(connected, state, map);
  const position = state?.position ?? null;
  const going = isNavigating(state?.navigation ?? null);

  const chooseGoal = ({ x, y }: Point) => {
    if (map && !going) {
      // Unless the user turns it, the robot keeps facing the way it went.
      const heading = position ? Math.atan2(y - position.y, x - position.x) : 0;
      setMarker({ x, y, heading });
    }
  };

  return (
    <div className="flex min-h-full flex-col gap-3 text-sm">
      <h1 className="sr-only">Map</h1>
      <MapCanvas
        map={map}
        scan={scan}
        path={going ? path : null}
        position={position}
        goal={going ? (state?.navigation?.goal ?? null) : null}
        marker={going ? null : marker}
        onTap={chooseGoal}
        onMarker={setMarker}
      />
      <div className="flex items-start justify-between gap-4">
        <ul aria-label="Why the robot may not go" className="min-h-5">
          {[...messages, ...(problem ? [problem] : [])].map((message) => (
            <li key={message} className="flex items-center gap-2 text-warning">
              <TriangleAlert className="size-4 shrink-0" />
              {message}
            </li>
          ))}
        </ul>
        <p
          aria-label="Position"
          className="whitespace-nowrap text-muted-foreground tabular-nums"
        >
          {position
            ? `${position.x.toFixed(1)}, ${position.y.toFixed(1)} m, ${toDegrees(position.heading)}°`
            : '–'}
        </p>
      </div>
      <StartRos />
      <NavigationPanel
        canGo={canGo}
        marker={marker}
        clearMarker={() => setMarker(null)}
      />
    </div>
  );
}
