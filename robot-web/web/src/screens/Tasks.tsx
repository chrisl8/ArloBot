import { useState, type ReactNode } from 'react';
import type { JobSettings, MapWaypoints } from '@robot-web/shared';
import { Play, Plus, X } from 'lucide-react';
import { ConfirmButton } from '@/components/ConfirmButton';
import { Button } from '@/components/ui/button';
import { Card, CardContent, CardHeader, CardTitle } from '@/components/ui/card';
import { Switch } from '@/components/ui/switch';
import { currentWaypoints } from '@/robot/mapView';
import {
  idleText,
  jobNames,
  jobText,
  lastIdleStopText,
  startProblem,
} from '@/robot/tasksView';
import { useMap } from '@/robot/useMap';
import { request, socket, useRobot, type TaskCommand } from '@/robot/useRobot';

const WAIT_CHOICES = [0, 10, 30, 60, 120, 300, 600];
const GO_HOME_CHOICES = [1, 2, 5, 10, 15, 30, 60];

const waitName = (seconds: number) =>
  seconds === 0
    ? 'No wait'
    : seconds < 60
      ? `${seconds} seconds`
      : seconds === 60
        ? '1 minute'
        : `${seconds / 60} minutes`;

const selectClass =
  'h-12 min-w-0 rounded-md border bg-transparent px-3 text-base';

/** A patrol is remembered in this browser, for each map. */
const patrolKey = (map: string) => `robot-web.patrol.${map}`;

function readPatrol(map: string | null): string[] {
  if (map === null) {
    return [];
  }
  try {
    const saved: unknown = JSON.parse(
      localStorage.getItem(patrolKey(map)) ?? '[]',
    );
    return Array.isArray(saved)
      ? saved.filter((name) => typeof name === 'string')
      : [];
  } catch {
    return [];
  }
}

/** Sends a command and remembers why it was refused. */
function useSender() {
  const [pending, setPending] = useState(false);
  const [problem, setProblem] = useState<string | null>(null);
  const send = async (command: TaskCommand): Promise<boolean> => {
    // Socket.io would keep this and send it on reconnecting, when it may no longer be wanted.
    if (!socket.connected) {
      return false;
    }
    setPending(true);
    setProblem(null);
    const reply = await request(command);
    setPending(false);
    setProblem((reply.ok ? reply.warning : reply.reason) ?? null);
    return reply.ok;
  };
  return { pending, problem, send };
}

function Section({ title, children }: { title: string; children: ReactNode }) {
  return (
    <Card className="gap-3 py-4" role="region" aria-label={title}>
      <CardHeader className="px-4">
        <CardTitle>
          <h2>{title}</h2>
        </CardTitle>
      </CardHeader>
      <CardContent className="flex flex-col items-start gap-3 px-4 text-sm">
        {children}
      </CardContent>
    </Card>
  );
}

function NowSection() {
  const state = useRobot((robot) => robot.state);
  const { pending, problem, send } = useSender();
  const job = state?.job ?? null;
  const last = state?.lastJob ?? null;

  return (
    <Section title="Now">
      {state && job ? (
        <div className="flex w-full flex-wrap items-center justify-between gap-3">
          <div>
            <p className="font-medium">{jobNames[job.kind]}</p>
            <p role="status">{jobText(job, state)}</p>
          </div>
          <Button
            size="lg"
            className="h-12"
            variant="outline"
            disabled={pending}
            onClick={() => void send({ type: 'cancelJob' })}
          >
            <X /> Cancel
          </Button>
        </div>
      ) : (
        <>
          <p role="status">No job is going on</p>
          {last && (
            <p
              aria-label="How the last job ended"
              className={last.ok ? 'text-muted-foreground' : 'text-warning'}
            >
              {jobNames[last.kind]}: {last.text}
            </p>
          )}
        </>
      )}
      {problem && <p className="text-warning">{problem}</p>}
    </Section>
  );
}

function PatrolPlaces({
  waypoints,
  places,
  setPlaces,
}: {
  waypoints: MapWaypoints | null;
  places: string[];
  setPlaces: (places: string[]) => void;
}) {
  const names = waypoints?.places?.map(({ name }) => name) ?? [];
  return (
    <div className="flex w-full flex-col gap-2">
      <p>Stops, in order:</p>
      {places.length === 0 ? (
        <p className="text-muted-foreground">
          Tap the waypoints below to add stops
        </p>
      ) : (
        <ol aria-label="Stops" className="flex w-full flex-col divide-y">
          {places.map((name, index) => (
            <li key={`${index}-${name}`} className="flex items-center gap-2">
              <span className="w-6 text-muted-foreground tabular-nums">
                {index + 1}.
              </span>
              <span
                className={
                  names.includes(name)
                    ? 'grow'
                    : 'grow text-warning line-through'
                }
              >
                {name}
              </span>
              <Button
                variant="ghost"
                className="size-12"
                aria-label={`Remove stop ${index + 1}, ${name}`}
                onClick={() => setPlaces(places.filter((_, i) => i !== index))}
              >
                <X />
              </Button>
            </li>
          ))}
        </ol>
      )}
      <div
        aria-label="Add a stop"
        role="group"
        className="flex flex-wrap gap-2"
      >
        {names.map((name) => (
          <Button
            key={name}
            variant="outline"
            className="h-12"
            aria-label={`Add ${name}`}
            disabled={places.length >= 50}
            onClick={() => setPlaces([...places, name])}
          >
            <Plus /> {name}
          </Button>
        ))}
      </div>
    </div>
  );
}

function StartSection() {
  const connected = useRobot((robot) => robot.connected);
  const state = useRobot((robot) => robot.state);
  const waypoints = currentWaypoints(
    state,
    useMap((data) => data.waypoints),
  );
  const map = waypoints?.map ?? null;
  const { pending, problem, send } = useSender();
  const [kind, setKind] = useState<JobSettings['kind']>('wander');
  const [waitSeconds, setWaitSeconds] = useState(60);
  const [repeat, setRepeat] = useState(false);
  // Read again when another map is loaded.
  const [patrol, setPatrol] = useState<{
    map: string | null;
    places: string[];
  }>(() => ({ map, places: readPatrol(map) }));
  if (patrol.map !== map) {
    setPatrol({ map, places: readPatrol(map) });
  }
  const setPlaces = (places: string[]) => {
    setPatrol({ map, places });
    if (map !== null) {
      localStorage.setItem(patrolKey(map), JSON.stringify(places));
    }
  };

  const settings: JobSettings =
    kind === 'wander'
      ? { kind, waitSeconds }
      : { kind, places: patrol.places, repeat, waitSeconds };
  const reason = startProblem(connected, state, waypoints, settings);

  return (
    <Section title="Start a job">
      <div role="radiogroup" aria-label="Job" className="flex gap-2">
        {(['wander', 'patrol'] as const).map((choice) => (
          <Button
            key={choice}
            role="radio"
            aria-checked={kind === choice}
            variant={kind === choice ? 'default' : 'outline'}
            className="h-12 min-w-24"
            onClick={() => setKind(choice)}
          >
            {jobNames[choice]}
          </Button>
        ))}
      </div>
      <p className="text-muted-foreground">
        {kind === 'wander'
          ? 'Goes to the waypoints in random order, until the job is ended.'
          : 'Goes to the chosen waypoints in this order.'}
      </p>
      {kind === 'patrol' && (
        <>
          <PatrolPlaces
            waypoints={waypoints}
            places={patrol.places}
            setPlaces={setPlaces}
          />
          <label className="flex min-h-12 items-center gap-3">
            <Switch checked={repeat} onCheckedChange={setRepeat} />
            Start again from the first stop
          </label>
        </>
      )}
      <label className="flex flex-wrap items-center gap-3">
        Wait at each place
        <select
          className={selectClass}
          value={waitSeconds}
          onChange={(event) => setWaitSeconds(Number(event.target.value))}
        >
          {WAIT_CHOICES.map((seconds) => (
            <option key={seconds} value={seconds}>
              {waitName(seconds)}
            </option>
          ))}
        </select>
      </label>
      {reason && <p className="text-muted-foreground">{reason}</p>}
      <ConfirmButton
        about={`starting to ${kind}`}
        question="The robot will drive by itself until the job ends. STOP, the joystick or Cancel end it."
        confirm="Yes, start"
        disabled={reason !== null || pending}
        onConfirm={() =>
          void send({
            type: 'startJob',
            job: settings,
            stateTime: useRobot.getState().state?.time ?? 0,
          })
        }
      >
        <Play /> Start
      </ConfirmButton>
      {problem && <p className="text-warning">{problem}</p>}
    </Section>
  );
}

function GoHomeSection() {
  const state = useRobot((robot) => robot.state);
  const { pending, problem, send } = useSender();
  const goHome = state?.goHome ?? null;
  const set = (on: boolean, minutes: number) =>
    void send({ type: 'setGoHome', on, minutes });

  return (
    <Section title="Go home when idle">
      <p className="text-muted-foreground">
        Goes back to Home when nobody has driven the robot for a while. This is
        off whenever the robot&rsquo;s server starts.
      </p>
      <label className="flex min-h-12 items-center gap-3">
        <Switch
          checked={goHome?.on ?? false}
          disabled={!goHome || pending}
          onCheckedChange={(on) => goHome && set(on, goHome.minutes)}
        />
        Go home after
        <select
          aria-label="Minutes before going home"
          className={selectClass}
          value={goHome?.minutes ?? 5}
          disabled={!goHome || pending}
          onChange={(event) =>
            goHome && set(goHome.on, Number(event.target.value))
          }
        >
          {GO_HOME_CHOICES.map((minutes) => (
            <option key={minutes} value={minutes}>
              {minutes === 1 ? '1 minute' : `${minutes} minutes`}
            </option>
          ))}
        </select>
      </label>
      {state && goHome?.on && goHome.startsAt !== null && (
        <p role="status">
          Leaves for Home at the latest in{' '}
          {Math.max(0, Math.ceil((goHome.startsAt - state.time) / 60_000))}{' '}
          minutes
        </p>
      )}
      {problem && <p className="text-warning">{problem}</p>}
    </Section>
  );
}

function IdleSection() {
  const state = useRobot((robot) => robot.state);
  const { pending, problem, send } = useSender();
  if (!state) {
    return null;
  }
  const { idle } = state;
  const lastStop = lastIdleStopText(state);

  return (
    <Section title="Idle timeout">
      <p className="text-muted-foreground">
        Stops ROS after {idle.minutes} minutes without driving, to save the
        batteries.
      </p>
      <p role="status">{idleText(state)}</p>
      {idle.minutes > 0 && (
        <label className="flex min-h-12 items-center gap-3">
          <Switch
            checked={idle.pausedUntil !== null}
            disabled={pending}
            onCheckedChange={(paused) =>
              void send({ type: 'pauseIdleTimeout', paused })
            }
          />
          Keep ROS running (for 2 hours after this page was last used)
        </label>
      )}
      {lastStop && <p>{lastStop}</p>}
      {problem && <p className="text-warning">{problem}</p>}
    </Section>
  );
}

export function Tasks() {
  return (
    <div className="flex flex-col gap-3">
      <h1 className="sr-only">Tasks</h1>
      <NowSection />
      <StartSection />
      <GoHomeSection />
      <IdleSection />
    </div>
  );
}
