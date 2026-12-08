import type { Server as HttpServer } from 'node:http';
import {
  commandSchema,
  type ClientToServerEvents,
  type Command,
  type CommandReply,
  type ServerToClientEvents,
} from '@robot-web/shared';
import { Server } from 'socket.io';
import type { Drive } from '../robot/Drive.ts';
import type { EmergencyStop } from '../robot/EmergencyStop.ts';
import type { RosControl } from '../robot/RosControl.ts';
import type { StateStore } from '../robot/StateStore.ts';

const STATE_INTERVAL_MS = 100;

/** Browsers may open a WebSocket to any site, so only accept our own page. */
export function isSameOrigin(
  origin: string | undefined,
  host: string | undefined,
): boolean {
  if (origin === undefined) {
    return true; // Not a browser
  }
  return URL.canParse(origin) && new URL(origin).host === host;
}

/** Connects browsers to the robot. */
export class Gateway {
  readonly #io: Server<ClientToServerEvents, ServerToClientEvents>;
  readonly #emergencyStop: EmergencyStop;
  readonly #drive: Drive;
  readonly #rosControl: RosControl;
  readonly #sendTimer: NodeJS.Timeout;

  constructor(
    http: HttpServer,
    state: StateStore,
    emergencyStop: EmergencyStop,
    drive: Drive,
    rosControl: RosControl,
  ) {
    this.#emergencyStop = emergencyStop;
    this.#drive = drive;
    this.#rosControl = rosControl;
    this.#io = new Server(http, {
      serveClient: false,
      // The defaults take 45 seconds to notice a lost connection,
      // and the page must say promptly that STOP won't work.
      pingInterval: 2000,
      pingTimeout: 3000,
      allowRequest: (request, callback) =>
        callback(
          null,
          isSameOrigin(request.headers.origin, request.headers.host),
        ),
    });
    this.#io.on('connection', (socket) => {
      socket.emit('state', state.get());
      socket.on('command', (command, reply) => {
        void this.#handle(socket.id, command).then((result) => {
          // A client can leave this out, whatever the types say.
          if (typeof reply === 'function') {
            reply(result);
          }
        });
      });
      socket.on('disconnect', () => drive.letGo(socket.id));
    });
    // Sent even if nothing changed, because driving needs a recent state.
    // Volatile means that a slow connection skips some instead of falling behind.
    this.#sendTimer = setInterval(() => {
      this.#io.volatile.emit('state', state.get());
    }, STATE_INTERVAL_MS);
  }

  async close(): Promise<void> {
    clearInterval(this.#sendTimer);
    await this.#io.close();
  }

  async #handle(browser: string, raw: unknown): Promise<CommandReply> {
    const command = commandSchema.safeParse(raw);
    if (!command.success) {
      return { ok: false, reason: 'The server does not know this command' };
    }
    try {
      return await this.#run(browser, command.data);
    } catch (error) {
      console.error(error);
      return { ok: false, reason: 'The server had an internal error' };
    }
  }

  #run(
    browser: string,
    command: Command,
  ): CommandReply | Promise<CommandReply> {
    switch (command.type) {
      case 'stop':
        return this.#emergencyStop.stop();
      case 'resume':
        return this.#emergencyStop.resume();
      case 'startRos':
        return this.#rosControl.start();
      case 'stopRos':
        return this.#rosControl.stop();
      case 'drive':
        return this.#drive.drive(browser, command);
    }
  }
}
