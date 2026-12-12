import { useState } from 'react';
import { isNavigating, isReplacingMap, type Pose } from '@robot-web/shared';
import { TriangleAlert } from 'lucide-react';
import { Link } from 'react-router';
import type { Point } from '@/robot/mapGeometry';
import { currentWaypoints, mapView } from '@/robot/mapView';
import { jobNames, jobText } from '@/robot/tasksView';
import { useMap, useWatchMap } from '@/robot/useMap';
import { useRobot } from '@/robot/useRobot';
import { MapCanvas } from './MapCanvas';
import { MapsPanel } from './MapsPanel';
import { NavigationPanel } from './NavigationPanel';
import { PlacingPanel } from './PlacingPanel';
import { StartRos } from './RosCard';

const toDegrees = (radians: number) => Math.round((radians * 180) / Math.PI);

/** Rounded first, because toFixed alone can give -0.0. */
const metres = (value: number) => (Math.round(value * 10) / 10).toFixed(1);

export function Map() {
  useWatchMap();
  const { connected, state } = useRobot();
  const { map, scan, path, problem } = useMap();
  const [marker, setMarker] = useState<Pose | null>(null);
  /** Where the user says that the robot is, while they are still moving it. */
  const [chosenPlace, setPlace] = useState<Pose | null>(null);
  const waypoints = currentWaypoints(
    state,
    useMap((data) => data.waypoints),
  );
  const { canGo, messages } = mapView(connected, state, map);
  const position = state?.position ?? null;
  const going = isNavigating(state?.navigation ?? null);

  // Both belong to the map that was there when the user chose them. Another
  // map must not get them, also not if it came while this was disconnected.
  const mapMayChange = !state?.rosConnected || isReplacingMap(state.map);
  if (mapMayChange && (marker || chosenPlace)) {
    setMarker(null);
    setPlace(null);
  }
  const place = state?.map.loaded?.mode === 'using' ? chosenPlace : null;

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
        scan={scan && place ? { ...scan, position: place } : scan}
        path={going ? path : null}
        position={place ? null : position}
        goal={going ? (state?.navigation?.goal ?? null) : null}
        waypoints={waypoints?.places ?? []}
        marker={place ?? (going ? null : marker)}
        onTap={(point) =>
          place ? setPlace({ ...place, ...point }) : chooseGoal(point)
        }
        onMarker={place ? setPlace : setMarker}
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
            ? `${metres(position.x)}, ${metres(position.y)} m, ${toDegrees(position.heading)}°`
            : '–'}
        </p>
      </div>
      <StartRos />
      {state?.job && (
        <p role="status" aria-label="Job" className="flex flex-wrap gap-x-2">
          <span>
            {jobNames[state.job.kind]}: {jobText(state.job, state)}
          </span>
          <Link to="/tasks" className="underline underline-offset-4">
            Tasks
          </Link>
        </p>
      )}
      {place ? (
        <PlacingPanel
          place={place}
          setPlace={setPlace}
          waypoints={waypoints}
          close={() => setPlace(null)}
        />
      ) : (
        <>
          <NavigationPanel
            canGo={canGo}
            marker={marker}
            setMarker={setMarker}
            waypoints={waypoints}
          />
          <MapsPanel
            startPlacing={() => {
              setMarker(null); // It would be on the wrong place too.
              setPlace(position ?? { x: 0, y: 0, heading: 0 });
            }}
          />
        </>
      )}
    </div>
  );
}
