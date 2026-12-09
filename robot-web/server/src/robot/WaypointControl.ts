import { EventEmitter } from 'node:events';
import type { CommandReply, MapWaypoints, Pose } from '@robot-web/shared';
import { HOME, type MapFiles, type Waypoints } from './MapFiles.ts';
import type { StateStore } from './StateStore.ts';

const refuse = (reason: string): CommandReply => ({ ok: false, reason });

/** The waypoints of the map that the robot has now. A map that isn't saved has none. */
export class WaypointControl extends EventEmitter<{
  waypoints: [waypoints: MapWaypoints | null];
}> {
  readonly #state: StateStore;
  readonly #files: MapFiles;
  #waypoints: MapWaypoints | null = null;

  constructor(state: StateStore, files: MapFiles) {
    super();
    this.#state = state;
    this.#files = files;
    state.on('change', this.#checkMap);
  }

  get waypoints(): MapWaypoints | null {
    return this.#waypoints;
  }

  /** The browser says which map it means, as another one may have been loaded meanwhile. */
  save(
    map: string,
    name: string,
    position: Pose,
    replace: boolean,
  ): CommandReply {
    return this.#change(map, (waypoints) => {
      if (!replace && Object.hasOwn(waypoints, name)) {
        throw new Error(`There already is a waypoint ${name}`);
      }
      return { ...waypoints, [name]: position };
    });
  }

  delete(map: string, name: string): CommandReply {
    if (name === HOME) {
      return refuse(`${HOME} can be moved, but not deleted`);
    }
    return this.#change(map, (waypoints) =>
      Object.fromEntries(
        Object.entries(waypoints).filter(([other]) => other !== name),
      ),
    );
  }

  close(): void {
    this.#state.off('change', this.#checkMap);
    this.removeAllListeners();
  }

  readonly #checkMap = () => {
    const name = this.#state.get().map.loaded?.name ?? null;
    if (name !== (this.#waypoints?.map ?? null)) {
      this.#publish(name);
    }
  };

  #change(
    map: string,
    change: (waypoints: Waypoints) => Waypoints,
  ): CommandReply {
    const { loaded, task } = this.#state.get().map;
    if (task) {
      return refuse('Wait until the robot has finished with the map');
    }
    if (loaded?.name !== map) {
      return refuse(`The robot no longer has the map ${map}`);
    }
    try {
      // This also refuses to write over a file that can't be read.
      this.#files.writeWaypoints(map, change(this.#files.readWaypoints(map)));
    } catch (error) {
      return refuse(error instanceof Error ? error.message : String(error));
    }
    this.#publish(map);
    return { ok: true };
  }

  #publish(map: string | null): void {
    this.#waypoints = map === null ? null : { map, places: this.#read(map) };
    this.emit('waypoints', this.#waypoints);
  }

  #read(map: string): MapWaypoints['places'] {
    try {
      const { [HOME]: home, ...others } = this.#files.readWaypoints(map);
      return [
        ...(home ? [{ name: HOME, position: home }] : []),
        ...Object.entries(others)
          .map(([name, position]) => ({ name, position }))
          .sort((a, b) => a.name.localeCompare(b.name)),
      ];
    } catch (error) {
      console.error(error);
      return null;
    }
  }
}
