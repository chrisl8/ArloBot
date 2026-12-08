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

interface RobotStore {
  connected: boolean;
  /** Null until the server sends it, and whenever there is no connection. */
  state: RobotState | null;
  pending: Command['type'] | null;
  /** What went wrong with the last command. */
  problem: { command: Command['type']; text: string; warning: boolean } | null;
}

export const useRobot = create<RobotStore>(() => ({
  connected: false,
  state: null,
  pending: null,
  problem: null,
}));

const socket: Socket<ServerToClientEvents, ClientToServerEvents> = io({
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

let lastCommand = 0;

export async function sendCommand(command: Command): Promise<void> {
  // Socket.io would keep this and send it on reconnecting, when it may no longer be wanted.
  if (!socket.connected) {
    return;
  }
  lastCommand += 1;
  const thisCommand = lastCommand;
  useRobot.setState({ pending: command.type, problem: null });

  let reply: CommandReply;
  try {
    reply = commandReplySchema.parse(
      await socket.timeout(REPLY_TIMEOUT_MS).emitWithAck('command', command),
    );
  } catch {
    reply = { ok: false, reason: 'No reply from the server' };
  }
  if (thisCommand !== lastCommand) {
    return; // A newer command has replaced this one.
  }
  const text = reply.ok ? reply.warning : reply.reason;
  useRobot.setState({
    pending: null,
    problem: text ? { command: command.type, text, warning: reply.ok } : null,
  });
}
