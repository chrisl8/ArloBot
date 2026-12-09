import type { MapWaypoints, Pose } from '@robot-web/shared';
import { MapPin, Trash2 } from 'lucide-react';
import { ConfirmButton } from '@/components/ConfirmButton';
import { SaveAs } from '@/components/SaveAs';
import { Button } from '@/components/ui/button';
import { sendMapCommand, useMap } from '@/robot/useMap';

/** Choosing one only places the marker. The robot goes when the user presses Go. */
export function WaypointsPanel({
  waypoints,
  marker,
  position,
  choose,
  close,
}: {
  waypoints: MapWaypoints | null;
  marker: Pose | null;
  position: Pose | null;
  choose: (place: Pose) => void;
  close: () => void;
}) {
  const pending = useMap((map) => map.pending);
  if (!waypoints) {
    return (
      <p className="text-muted-foreground">
        Waypoints belong to a saved map, so save or load one first
      </p>
    );
  }
  const { map, places } = waypoints;
  if (!places) {
    return (
      <p className="text-warning">The waypoints of {map} can&apos;t be read</p>
    );
  }
  const place = marker ?? position;

  return (
    <section aria-label="Waypoints" className="flex flex-col gap-2">
      <ul className="divide-y">
        {places.map(({ name, position: there }) => (
          <li key={name} className="flex flex-wrap items-center gap-2 py-2">
            <Button
              size="lg"
              className="h-12 min-w-0 grow justify-start"
              variant="ghost"
              onClick={() => {
                choose(there);
                close();
              }}
            >
              <MapPin /> <span className="truncate">{name}</span>
            </Button>
            {name !== 'Home' && (
              <ConfirmButton
                about={`deleting ${name}`}
                question={`This deletes the waypoint ${name}.`}
                confirm="Yes, delete it"
                aria-label={`Delete ${name}`}
                disabled={pending}
                onConfirm={() =>
                  void sendMapCommand({ type: 'deleteWaypoint', map, name })
                }
              >
                <Trash2 />
              </ConfirmButton>
            )}
          </li>
        ))}
      </ul>
      <SaveAs
        what="waypoint"
        taken={places.map(({ name }) => name)}
        disabled={pending || !place}
        onSave={(name, replace) => {
          if (place) {
            void sendMapCommand({
              type: 'saveWaypoint',
              map,
              name,
              position: place,
              replace,
            });
          }
        }}
      >
        {marker ? 'Save the marker' : 'Save where the robot is'}
      </SaveAs>
    </section>
  );
}
