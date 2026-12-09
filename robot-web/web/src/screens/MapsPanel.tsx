import { useState } from 'react';
import type { MapStatus } from '@robot-web/shared';
import { FilePlus, MapPinned, Pencil, Trash2 } from 'lucide-react';
import { ConfirmButton } from '@/components/ConfirmButton';
import { SaveAs } from '@/components/SaveAs';
import { Button } from '@/components/ui/button';
import { mapStatusText } from '@/robot/mapView';
import { sendMapCommand, useMap } from '@/robot/useMap';
import { useRobot, type MapCommand } from '@/robot/useRobot';

const LOSE_CHANGES = 'What is not saved of the current map will be lost.';

function Maps({
  loaded,
  disabled,
  close,
}: {
  loaded: MapStatus['loaded'];
  disabled: boolean;
  /** To make room for the map. */
  close: () => void;
}) {
  const maps = useMap((map) => map.maps);
  const losing = loaded?.mode === 'mapping' ? LOSE_CHANGES : null;
  const send = async (command: MapCommand) => {
    if (await sendMapCommand(command)) {
      close();
    }
  };

  return (
    <div className="flex flex-col gap-4">
      {loaded?.mode === 'mapping' && (
        <SaveAs
          key={loaded.name}
          what="map"
          initial={loaded.name ?? ''}
          taken={maps?.map(({ name }) => name) ?? []}
          disabled={disabled}
          onSave={(name, replace) =>
            void sendMapCommand({ type: 'saveMap', name, replace })
          }
        >
          Save
        </SaveAs>
      )}
      <div className="flex flex-wrap gap-2">
        {loaded?.mode === 'using' && loaded.name !== null && (
          <Button
            size="lg"
            className="h-12"
            variant="outline"
            disabled={disabled}
            onClick={() => void send({ type: 'continueMapping' })}
          >
            <Pencil /> Continue mapping
          </Button>
        )}
        <ConfirmButton
          about="starting a new map"
          question={losing}
          confirm="Yes, start a new map"
          disabled={disabled || !loaded}
          onConfirm={() => void send({ type: 'newMap' })}
        >
          <FilePlus /> New map
        </ConfirmButton>
      </div>
      {maps?.length === 0 && (
        <p className="text-muted-foreground">There are no saved maps</p>
      )}
      <ul aria-label="Saved maps" className="divide-y">
        {maps?.map(({ name }) => (
          <li key={name} className="flex flex-wrap items-center gap-2 py-2">
            <span className="grow wrap-anywhere">{name}</span>
            <ConfirmButton
              about={`loading ${name}`}
              question={losing}
              confirm="Yes, load it"
              aria-label={`Load ${name}`}
              disabled={disabled || !loaded}
              onConfirm={() => void send({ type: 'loadMap', name })}
            >
              Load
            </ConfirmButton>
            <ConfirmButton
              about={`deleting ${name}`}
              question={`This deletes ${name} and its waypoints.`}
              confirm="Yes, delete it"
              aria-label={`Delete ${name}`}
              disabled={disabled || loaded?.name === name}
              onConfirm={() => void sendMapCommand({ type: 'deleteMap', name })}
            >
              <Trash2 />
            </ConfirmButton>
          </li>
        ))}
      </ul>
    </div>
  );
}

/** Which map this is, and everything that can be done with it. */
export function MapsPanel({ startPlacing }: { startPlacing: () => void }) {
  const state = useRobot((robot) => robot.state);
  const pending = useMap((map) => map.pending);
  const [open, setOpen] = useState(false);
  if (!state) {
    return null;
  }
  const { loaded, task, result } = state.map;
  const disabled = pending || task !== null;

  return (
    <section aria-label="Maps" className="flex flex-col gap-3 border-t pt-3">
      <div className="flex flex-wrap items-center gap-2">
        <p aria-label="Current map" className="grow">
          {mapStatusText(state)}
        </p>
        {loaded?.mode === 'using' && loaded.name !== null && (
          <Button
            size="lg"
            className="h-12"
            variant="outline"
            disabled={disabled}
            onClick={() => {
              setOpen(false);
              startPlacing();
            }}
          >
            <MapPinned /> Wrong place?
          </Button>
        )}
        <Button
          size="lg"
          className="h-12"
          variant="outline"
          aria-expanded={open}
          onClick={() => setOpen(!open)}
        >
          Maps
        </Button>
      </div>
      {result && (
        <p
          role="status"
          className={result.ok ? 'text-muted-foreground' : 'text-warning'}
        >
          {result.text}
        </p>
      )}
      {open && (
        <Maps
          loaded={loaded}
          disabled={disabled}
          close={() => setOpen(false)}
        />
      )}
    </section>
  );
}
