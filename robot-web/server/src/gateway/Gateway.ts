import type { Server as HttpServer } from 'node:http';
import {
  commandSchema,
  type ClientToServerEvents,
  type Command,
  type CommandReply,
  type ServerToClientEvents,
} from '@robot-web/shared';
import { Server } from 'socket.io';
import type { IdleTimeout } from '../brain/IdleTimeout.ts';
import type { Jobs } from '../brain/Jobs.ts';
import type { Drive } from '../robot/Drive.ts';
import type { EmergencyStop } from '../robot/EmergencyStop.ts';
import type { MapControl } from '../robot/MapControl.ts';
import type { MapFeed } from '../robot/MapFeed.ts';
import type { Navigation } from '../robot/Navigation.ts';
import type { RosControl } from '../robot/RosControl.ts';
import type { SensorFeed } from '../robot/SensorFeed.ts';
import type { ShutDown } from '../robot/ShutDown.ts';
import type { StateStore } from '../robot/StateStore.ts';
import type { WaypointControl } from '../robot/WaypointControl.ts';

const STATE_INTERVAL_MS = 100;
/** The browsers that show the map. */
const MAP_ROOM = 'map';
/** The browsers that show the sensors. */
const SENSOR_ROOM = 'sensors';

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
  readonly #navigation: Navigation;
  readonly #mapControl: MapControl;
  readonly #waypointControl: WaypointControl;
  readonly #rosControl: RosControl;
  readonly #sensorFeed: SensorFeed;
  readonly #shutDown: ShutDown;
  readonly #idleTimeout: IdleTimeout;
  readonly #jobs: Jobs;
  readonly #sendTimer: NodeJS.Timeout;

  constructor(
    http: HttpServer,
    state: StateStore,
    mapFeed: MapFeed,
    emergencyStop: EmergencyStop,
    drive: Drive,
    navigation: Navigation,
    mapControl: MapControl,
    waypointControl: WaypointControl,
    rosControl: RosControl,
    sensorFeed: SensorFeed,
    shutDown: ShutDown,
    idleTimeout: IdleTimeout,
    jobs: Jobs,
  ) {
    this.#emergencyStop = emergencyStop;
    this.#drive = drive;
    this.#navigation = navigation;
    this.#mapControl = mapControl;
    this.#waypointControl = waypointControl;
    this.#rosControl = rosControl;
    this.#sensorFeed = sensorFeed;
    this.#shutDown = shutDown;
    this.#idleTimeout = idleTimeout;
    this.#jobs = jobs;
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
      socket.emit('maps', mapControl.maps);
      socket.emit('waypoints', waypointControl.waypoints);
      socket.on('command', (command, reply) => {
        void this.#handle(socket.id, command).then((result) => {
          // A client can leave this out, whatever the types say.
          if (typeof reply === 'function') {
            reply(result);
          }
        });
      });
      socket.on('watchMap', (watching) => {
        if (watching === true) {
          void socket.join(MAP_ROOM);
          socket.emit('map', mapFeed.map);
          socket.emit('scan', mapFeed.scan);
          socket.emit('path', mapFeed.path);
        } else {
          void socket.leave(MAP_ROOM);
        }
        mapFeed.watch(socket.id, watching === true);
      });
      socket.on('watchSensors', (watching) => {
        if (watching === true) {
          void socket.join(SENSOR_ROOM);
          socket.emit('sensors', sensorFeed.report);
        } else {
          void socket.leave(SENSOR_ROOM);
        }
        sensorFeed.watch(socket.id, watching === true);
      });
      socket.on('disconnect', () => {
        drive.letGo(socket.id);
        mapFeed.watch(socket.id, false);
        sensorFeed.watch(socket.id, false);
      });
    });
    mapControl.on('maps', (maps) => this.#io.emit('maps', maps));
    waypointControl.on('waypoints', (waypoints) =>
      this.#io.emit('waypoints', waypoints),
    );
    mapFeed.on('path', (path) => this.#io.to(MAP_ROOM).emit('path', path));
    mapFeed.on('map', (map) => this.#io.to(MAP_ROOM).emit('map', map));
    mapFeed.on('scan', (scan) => {
      const browsers = this.#io.to(MAP_ROOM);
      // A slow connection may skip a scan, but not the news that there are none.
      (scan ? browsers.volatile : browsers).emit('scan', scan);
    });
    // Button presses are counted, so a skipped report loses none.
    sensorFeed.on('report', (report) =>
      this.#io.to(SENSOR_ROOM).volatile.emit('sensors', report),
    );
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
    this.#idleTimeout.browserActive();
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
      case 'shutDown':
        return this.#shutDown.run();
      case 'drive':
        return this.#drive.drive(browser, command);
      case 'navigate': {
        const reply = this.#navigation.go(command);
        if (reply.ok) {
          this.#jobs.personTookOver();
        }
        return reply;
      }
      case 'cancelNavigation':
        return this.#navigation.cancel();
      case 'saveMap':
        return this.#mapControl.save(command.name, command.replace);
      case 'loadMap':
        return this.#mapControl.load(command.name);
      case 'setPosition':
        return this.#mapControl.setPosition(command.position);
      case 'continueMapping':
        return this.#mapControl.continueMapping();
      case 'newMap':
        return this.#mapControl.newMap();
      case 'deleteMap':
        return this.#mapControl.delete(command.name);
      case 'saveWaypoint':
        return this.#waypointControl.save(
          command.map,
          command.name,
          command.position,
          command.replace,
        );
      case 'deleteWaypoint':
        return this.#waypointControl.delete(command.map, command.name);
      case 'startJob':
        return this.#jobs.start(command.job, command.stateTime);
      case 'cancelJob':
        return this.#jobs.cancel();
      case 'setGoHome':
        return this.#jobs.setGoHome(command.on, command.minutes);
      case 'pauseIdleTimeout':
        return this.#idleTimeout.pause(command.paused);
      case 'setLed':
        return this.#sensorFeed.setLed(command.led, command.on);
    }
  }
}
