import {
  commandReplySchema,
  robotStateSchema,
  type ClientToServerEvents,
  type Command,
  type CommandReply,
  type RobotState,
  type ServerToClientEvents,
} from '@robot-web/shared';
import { io, type Socket } from 'socket.io-client';
import { create } from 'zustand';

/** Longer than the slowest Resume, which can wait for both Nav2 and the robot. */
const REPLY_TIMEOUT_MS = 6000;
const DRIVE_REPLY_TIMEOUT_MS = 1000;

/** The others are separate, so that they can't hide what happened to a STOP. */
type ButtonCommand = Extract<Command, { type: 'stop' | 'resume' }>;
type RosCommand = Extract<Command, { type: 'startRos' | 'stopRos' }>;
type LedCommand = Extract<Command, { type: 'setLed' }>;
type ShutDownCommand = Extract<Command, { type: 'shutDown' }>;
export type TaskCommand = Extract<
  Command,
  { type: 'startJob' | 'cancelJob' | 'setGoHome' | 'pauseIdleTimeout' }
>;
export type MapCommand = Extract<
  Command,
  {
    type:
      | 'navigate'
      | 'cancelNavigation'
      | 'saveMap'
      | 'loadMap'
      | 'setPosition'
      | 'continueMapping'
      | 'newMap'
      | 'deleteMap'
      | 'saveWaypoint'
      | 'deleteWaypoint';
  }
>;

interface RobotStore {
  connected: boolean;
  /** Null until the server sends it, and whenever there is no connection. */
  state: RobotState | null;
  pending: ButtonCommand['type'] | null;
  /** What went wrong with the last command. */
  problem: {
    command: ButtonCommand['type'];
    text: string;
    warning: boolean;
  } | null;
  /** Why the server refused the last joystick command. */
  driveProblem: string | null;
  rosPending: boolean;
  /** What went wrong with starting or stopping ROS. */
  rosProblem: string | null;
}

export const useRobot = create<RobotStore>(() => ({
  connected: false,
  state: null,
  pending: null,
  problem: null,
  driveProblem: null,
  rosPending: false,
  rosProblem: null,
}));

export const socket: Socket<ServerToClientEvents, ClientToServerEvents> = io({
  transports: ['websocket'],
  reconnectionDelayMax: 2000,
});

socket.on('connect', () => useRobot.setState({ connected: true }));
socket.on('disconnect', () =>
  useRobot.setState({ connected: false, state: null }),
);
socket.on('state', (raw) => {
  const result = robotStateSchema.safeParse(raw);
  if (!result.success) {
    // The page and the server are probably different versions.
    console.error(result.error);
    useRobot.setState({ state: null });
    return;
  }
  const state = result.data;
  useRobot.setState(({ problem }) => ({
    state,
    // A stop is repeated until it works, so its failure can be out of date.
    problem:
      problem?.command === 'stop' &&
      !problem.warning &&
      state.stop.confirmed === true
        ? null
        : problem,
  }));
});

export async function request(
  command:
    | ButtonCommand
    | RosCommand
    | MapCommand
    | LedCommand
    | ShutDownCommand
    | TaskCommand,
): Promise<CommandReply> {
  try {
    return commandReplySchema.parse(
      await socket.timeout(REPLY_TIMEOUT_MS).emitWithAck('command', command),
    );
  } catch {
    return { ok: false, reason: 'No reply from the server' };
  }
}

let lastCommand = 0;

export async function sendCommand(command: ButtonCommand): Promise<void> {
  // Socket.io would keep this and send it on reconnecting, when it may no longer be wanted.
  if (!socket.connected) {
    return;
  }
  lastCommand += 1;
  const thisCommand = lastCommand;
  useRobot.setState({ pending: command.type, problem: null });

  const reply = await request(command);
  if (thisCommand !== lastCommand) {
    return; // A newer command has replaced this one.
  }
  const text = reply.ok ? reply.warning : reply.reason;
  useRobot.setState({
    pending: null,
    problem: text ? { command: command.type, text, warning: reply.ok } : null,
  });
}

/** The reply only says that it was accepted. The state shows how it is going. */
export async function sendRosCommand(type: RosCommand['type']): Promise<void> {
  if (!socket.connected || useRobot.getState().rosPending) {
    return;
  }
  useRobot.setState({ rosPending: true, rosProblem: null });
  const reply = await request({ type });
  useRobot.setState({
    rosPending: false,
    rosProblem: (reply.ok ? reply.warning : reply.reason) ?? null,
  });
}

/** Call this repeatedly while the joystick is held, and with zeros when it is let go. */
export async function sendDrive(
  linear: number,
  angular: number,
): Promise<void> {
  const { state } = useRobot.getState();
  const moving = linear !== 0 || angular !== 0;
  // Without a connection the server has already stopped the robot.
  if (!socket.connected || (moving && !state)) {
    return;
  }
  // Movement is skipped if the connection is busy, but letting go must arrive.
  const sender = moving ? socket.volatile : socket;
  let driveProblem: string | null;
  try {
    const reply = commandReplySchema.parse(
      await sender.timeout(DRIVE_REPLY_TIMEOUT_MS).emitWithAck('command', {
        type: 'drive',
        linear,
        angular,
        stateTime: state?.time ?? 0,
      } satisfies Command),
    );
    driveProblem = reply.ok ? null : reply.reason;
  } catch {
    driveProblem = socket.connected ? 'No reply from the server' : null;
  }
  useRobot.setState({ driveProblem });
}
