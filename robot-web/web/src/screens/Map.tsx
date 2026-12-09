import { TriangleAlert } from 'lucide-react';
import { mapMessage } from '@/robot/mapView';
import { useMap, useWatchMap } from '@/robot/useMap';
import { useRobot } from '@/robot/useRobot';
import { MapCanvas } from './MapCanvas';
import { StartRos } from './RosCard';

const toDegrees = (radians: number) => Math.round((radians * 180) / Math.PI);

export function Map() {
  useWatchMap();
  const { connected, state } = useRobot();
  const { map, scan } = useMap();
  const message = mapMessage(connected, state, map);
  const position = state?.position ?? null;

  return (
    <div className="flex h-full flex-col gap-3">
      <h1 className="sr-only">Map</h1>
      <div className="flex min-h-6 flex-wrap items-center gap-x-4 gap-y-2 text-sm">
        {message && (
          <p role="status" className="flex items-center gap-2 text-warning">
            <TriangleAlert className="size-4 shrink-0" />
            {message}
          </p>
        )}
        <StartRos />
        <p
          aria-label="Position"
          className="ml-auto whitespace-nowrap text-muted-foreground tabular-nums"
        >
          {position
            ? `${position.x.toFixed(1)}, ${position.y.toFixed(1)} m, ${toDegrees(position.heading)}°`
            : '–'}
        </p>
      </div>
      <MapCanvas map={map} scan={scan} position={position} />
    </div>
  );
}
