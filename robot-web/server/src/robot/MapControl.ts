import { EventEmitter } from 'node:events';
import {
  isNavigating,
  type CommandReply,
  type MapStatus,
  type MapTask,
  type Pose,
  type SavedMap,
} from '@robot-web/shared';
import type { Drive } from './Drive.ts';
import type { MapFeed } from './MapFeed.ts';
import { HOME, type MapFiles } from './MapFiles.ts';
import type { Navigation } from './Navigation.ts';
import type { LoadedMap, RobotAdapter } from './RobotAdapter.ts';
import type { StateStore } from './StateStore.ts';

const READ_INTERVAL_MS = 3000;
const NAVIGATION_END_MS = 5000;
const POSITION_TIMEOUT_MS = 10_000;
/** Positions on the old map can still arrive for a moment after a new one was started. */
const NEW_MAP_SETTLE_MS = 1000;
/** slam_toolbox corrects a position by less than this, so further away is another map's. */
const MAX_CORRECTION = 1;

const message = (error: unknown) =>
  error instanceof Error ? error.message : String(error);

const refuse = (reason: string): CommandReply => ({ ok: false, reason });

/**
 * Saves and loads maps, one thing at a time.
 * Commands are answered when they are accepted, and the state shows how it goes.
 */
export class MapControl extends EventEmitter<{ maps: [maps: SavedMap[]] }> {
  readonly #robot: RobotAdapter;
  readonly #state: StateStore;
  readonly #files: MapFiles;
  readonly #feed: MapFeed;
  readonly #navigation: Navigation;
  readonly #drive: Drive;
  readonly #timer: NodeJS.Timeout;
  /** Null while slam_toolbox doesn't say. */
  #loaded: LoadedMap | null = null;
  #task: MapTask | null = null;
  #result: MapStatus['result'] = null;
  #readCount = 0;
  #closed = false;

  constructor(
    robot: RobotAdapter,
    state: StateStore,
    files: MapFiles,
    feed: MapFeed,
    navigation: Navigation,
    drive: Drive,
  ) {
    super();
    this.#robot = robot;
    this.#state = state;
    this.#files = files;
    this.#feed = feed;
    this.#navigation = navigation;
    this.#drive = drive;
    robot.on('connection', (connected) => {
      if (!connected) {
        this.#readCount += 1; // An answer that is still on its way is too old.
        this.#loaded = null;
        this.#result = null;
        this.#publish();
      }
      void this.#read();
    });
    this.#timer = setInterval(() => void this.#read(), READ_INTERVAL_MS);
  }

  get maps(): SavedMap[] {
    return this.#files.list();
  }

  save(name: string, replace: boolean): CommandReply {
    const refusal = this.#refusal();
    if (refusal) {
      return refusal;
    }
    const loaded = this.#loaded;
    if (loaded?.mode !== 'mapping') {
      return refuse('This map is only being used, so there is nothing to save');
    }
    if (!replace && this.#files.has(name)) {
      return refuse(`There already is a map ${name}`);
    }
    return this.#begin('saving', async () => {
      const waypoints =
        loaded.name === null
          ? { [HOME]: loaded.start }
          : this.#files.readWaypoints(loaded.name);
      await this.#robot.saveMap(this.#files.beginSave());
      this.#files.finishSave(name, waypoints);
      await this.#robot.setLoadedMap({ ...loaded, name });
      return `Saved as ${name}`;
    });
  }

  /** Assumes that the robot is at Home, unless this is the map that it is making. */
  load(name: string): CommandReply {
    const refusal = this.#refusal() ?? this.#movingRefusal();
    if (refusal) {
      return refusal;
    }
    if (!this.#files.has(name)) {
      return refuse(`There is no complete map ${name}`);
    }
    const { position } = this.#state.get();
    const same = this.#loaded?.mode === 'mapping' && this.#loaded.name === name;
    return this.#begin('loading', async () => {
      await this.#endNavigation();
      const home = this.#files.readWaypoints(name)[HOME];
      const start = (same && (this.#state.get().position ?? position)) || home;
      if (!start) {
        throw new Error(`${name} has no ${HOME}`);
      }
      await this.#replace(name, 'using', start);
      return `Loaded ${name}. Check that the lidar points line up with the walls`;
    });
  }

  /** The robot is somewhere else than it thinks. */
  setPosition(position: Pose): CommandReply {
    const refusal = this.#refusal() ?? this.#movingRefusal();
    if (refusal) {
      return refusal;
    }
    const loaded = this.#loaded;
    if (loaded?.mode !== 'using' || loaded.name === null) {
      return refuse('This only works with a loaded map that is not changed');
    }
    const { name } = loaded;
    if (!this.#files.has(name)) {
      return refuse(`There is no complete map ${name}`);
    }
    return this.#begin('positioning', async () => {
      await this.#endNavigation();
      await this.#replace(name, 'using', position);
      return 'Check that the lidar points line up with the walls';
    });
  }

  /** Adds to the loaded map from here on. */
  continueMapping(): CommandReply {
    const refusal = this.#refusal() ?? this.#movingRefusal();
    if (refusal) {
      return refusal;
    }
    const loaded = this.#loaded;
    if (loaded?.mode !== 'using' || loaded.name === null) {
      return refuse('Load a map first');
    }
    const { name } = loaded;
    if (!this.#files.has(name)) {
      return refuse(`There is no complete map ${name}`);
    }
    if (!this.#state.get().position) {
      return refuse("The robot doesn't know where it is");
    }
    return this.#begin('loading', async () => {
      await this.#endNavigation();
      const { position } = this.#state.get();
      if (!position) {
        throw new Error("The robot doesn't know where it is");
      }
      await this.#replace(name, 'mapping', position);
      return `Adding to ${name}`;
    });
  }

  newMap(): CommandReply {
    const refusal = this.#refusal() ?? this.#movingRefusal();
    if (refusal) {
      return refusal;
    }
    return this.#begin('clearing', async () => {
      await this.#endNavigation();
      const map: LoadedMap = {
        name: null,
        mode: 'mapping',
        start: { x: 0, y: 0, heading: 0 },
      };
      await this.#robot.setLoadedMap(map);
      this.#feed.forget();
      await this.#robot.newMap();
      this.#feed.forget();
      await new Promise((resolve) => setTimeout(resolve, NEW_MAP_SETTLE_MS));
      // A new map doesn't begin at zero if the robot has driven since ROS started.
      const start = await this.#nextPosition(() => true);
      await this.#robot.setLoadedMap({ ...map, start });
      return 'Started a new map';
    });
  }

  /** Also works without ROS. */
  delete(name: string): CommandReply {
    if (this.#task) {
      return refuse('Wait until the robot has finished with the map');
    }
    if (this.#loaded?.name === name) {
      return refuse(`${name} is in use`);
    }
    this.#files.delete(name);
    this.emit('maps', this.maps);
    return { ok: true };
  }

  close(): void {
    this.#closed = true;
    clearInterval(this.#timer);
    this.removeAllListeners();
  }

  #refusal(): CommandReply | undefined {
    if (!this.#state.get().rosConnected) {
      return refuse('ROS is not running');
    }
    if (this.#task) {
      return refuse('Wait until the robot has finished with the map');
    }
    if (!this.#loaded) {
      return refuse('slam_toolbox is not answering');
    }
    return undefined;
  }

  #movingRefusal(): CommandReply | undefined {
    return this.#drive.active
      ? refuse('Somebody is driving the robot')
      : undefined;
  }

  /** The work returns what to tell the user. */
  #begin(task: MapTask, work: () => Promise<string>): CommandReply {
    this.#task = task;
    this.#result = null;
    this.#readCount += 1; // What is being read now may be about to change.
    this.#publish();
    void this.#finish(work);
    return { ok: true };
  }

  async #finish(work: () => Promise<string>): Promise<void> {
    let result: MapStatus['result'];
    try {
      result = { ok: true, text: await work() };
    } catch (error) {
      result = { ok: false, text: message(error) };
    }
    if (this.#closed) {
      return;
    }
    // Read it first, so that the page never shows a result with the previous map.
    const loaded = await this.#readLoaded();
    this.#task = null;
    this.#loaded = this.#state.get().rosConnected ? loaded : null;
    this.#result = result;
    this.#publish();
    this.emit('maps', this.maps);
  }

  async #replace(
    name: string,
    mode: LoadedMap['mode'],
    position: Pose,
  ): Promise<void> {
    const start = this.#files.readWaypoints(name)[HOME] ?? position;
    // If this goes wrong halfway, nobody knows which map it is.
    await this.#robot.setLoadedMap({ name: null, mode, start });
    this.#feed.forget();
    await this.#robot.loadMap(this.#files.path(name), mode, position);
    this.#feed.forget();
    // slam_toolbox gives the same answer whether it worked or not.
    await this.#nextPosition(
      ({ x, y }) => Math.hypot(x - position.x, y - position.y) < MAX_CORRECTION,
    );
    await this.#robot.setLoadedMap({ name, mode, start });
  }

  async #endNavigation(): Promise<void> {
    if (!isNavigating(this.#state.get().navigation)) {
      return;
    }
    const reply = await this.#navigation.cancel();
    if (!reply.ok) {
      throw new Error(reply.reason);
    }
    await new Promise<void>((resolve, reject) => {
      const check = () => {
        if (!isNavigating(this.#state.get().navigation)) {
          done();
          resolve();
        }
      };
      const timer = setTimeout(() => {
        done();
        reject(new Error('The robot is still going somewhere'));
      }, NAVIGATION_END_MS);
      const done = () => {
        clearTimeout(timer);
        this.#state.off('change', check);
      };
      this.#state.on('change', check);
      check();
    });
  }

  #nextPosition(fits: (position: Pose) => boolean): Promise<Pose> {
    return new Promise((resolve, reject) => {
      const check = (position: Pose) => {
        if (fits(position)) {
          done();
          resolve(position);
        }
      };
      const timer = setTimeout(() => {
        done();
        reject(
          new Error(
            'The robot did not find its position on the map. Is the lidar running?',
          ),
        );
      }, POSITION_TIMEOUT_MS);
      const done = () => {
        clearTimeout(timer);
        this.#robot.off('position', check);
      };
      this.#robot.on('position', check);
    });
  }

  async #readLoaded(): Promise<LoadedMap | null> {
    try {
      return await this.#robot.getLoadedMap();
    } catch {
      return null;
    }
  }

  async #read(): Promise<void> {
    if (this.#task || !this.#state.get().rosConnected) {
      return;
    }
    this.#readCount += 1;
    const thisRead = this.#readCount;
    const loaded = await this.#readLoaded();
    if (!this.#closed && thisRead === this.#readCount) {
      this.#loaded = loaded;
      this.#publish();
    }
  }

  #publish(): void {
    const loaded = this.#loaded;
    this.#state.setMapStatus({
      loaded: loaded && { name: loaded.name, mode: loaded.mode },
      task: this.#task,
      result: this.#result,
    });
  }
}
