import {
  isNavigating,
  isReplacingMap,
  type CommandReply,
  type GoHome,
  type Job,
  type JobKind,
  type JobResult,
  type JobSettings,
  type Pose,
} from '@robot-web/shared';
import { HOME } from '../robot/MapFiles.ts';
import type { Navigation, TripEnd } from '../robot/Navigation.ts';
import type { RobotAdapter } from '../robot/RobotAdapter.ts';
import type { StateStore } from '../robot/StateStore.ts';
import type { WaypointControl } from '../robot/WaypointControl.ts';

/** Start must be based on a state that the browser received this recently, as Go is. */
const MAX_STATE_AGE_MS = 2000;
const CHECK_MS = 1000;
/** Closer than this to a place, the robot is there already. */
export const NEAR_M = 0.3;
const DEFAULT_GO_HOME_MINUTES = 5;

const refuse = (reason: string): CommandReply => ({ ok: false, reason });
const apart = (a: Pose, b: Pose) => Math.hypot(a.x - b.x, a.y - b.y);

interface Running {
  kind: JobKind;
  /** The map that the waypoints belong to. */
  map: string;
  /** For a patrol, the places in order. */
  places: string[];
  repeat: boolean;
  waitSeconds: number;
  status: Job['status'];
  place: string;
  /** The place it last arrived at. */
  previous: string | null;
  step: number;
  lap: number;
  waitUntil: number | null;
  /** Whether our goal is with Navigation now. */
  tripInFlight: boolean;
}

/**
 * Runs one job at a time: a wander, a patrol, or going home when idle.
 * Every goal goes through Navigation, with all its checks.
 * A job ends for good when the robot may no longer move, and Resume never continues it.
 */
export class Jobs {
  readonly #state: StateStore;
  readonly #navigation: Navigation;
  readonly #waypoints: WaypointControl;
  readonly #robot: RobotAdapter;
  readonly #isDriving: () => boolean;
  readonly #random: () => number;
  #job: Running | undefined;
  #lastJob: JobResult | null = null;
  #goHome = { on: false, minutes: DEFAULT_GO_HOME_MINUTES };
  /** For going home: the last speed command, or the last moment the robot could not move. */
  #lastActivity = performance.now();
  #waitTimer: NodeJS.Timeout | undefined;
  readonly #timer: NodeJS.Timeout;
  #published = '';
  readonly #onCommanded = () => {
    this.#lastActivity = performance.now();
  };
  readonly #onChange = () => this.#check();

  constructor(
    state: StateStore,
    navigation: Navigation,
    waypoints: WaypointControl,
    robot: RobotAdapter,
    isDriving: () => boolean,
    random: () => number = Math.random,
  ) {
    this.#state = state;
    this.#navigation = navigation;
    this.#waypoints = waypoints;
    this.#robot = robot;
    this.#isDriving = isDriving;
    this.#random = random;
    robot.on('commanded', this.#onCommanded);
    state.on('change', this.#onChange);
    this.#timer = setInterval(() => this.#check(), CHECK_MS);
    this.#publish();
  }

  /** A job goes on, also while it waits at a place. */
  get busy(): boolean {
    return this.#job !== undefined;
  }

  start(settings: JobSettings, stateTime: number): CommandReply {
    if (this.#job) {
      return refuse('A job is already going on. Cancel it first');
    }
    const age = this.#state.get().time - stateTime;
    if (age < 0 || age > MAX_STATE_AGE_MS) {
      return refuse('The connection is too slow. Press Start again');
    }
    const problem = this.#cannotStart();
    if (problem) {
      return refuse(problem);
    }
    const { map, names } = this.#places();
    if (settings.kind === 'wander' && names.length < 2) {
      return refuse('Wandering needs at least 2 waypoints');
    }
    if (settings.kind === 'patrol') {
      const missing = settings.places.find((name) => !names.includes(name));
      if (missing !== undefined) {
        return refuse(`There is no waypoint ${missing}`);
      }
      if (settings.repeat && settings.places.length < 2) {
        return refuse('A patrol that repeats needs at least 2 places');
      }
    }
    return this.#begin({
      kind: settings.kind,
      map,
      places: settings.kind === 'patrol' ? settings.places : [],
      repeat: settings.kind === 'patrol' && settings.repeat,
      waitSeconds: settings.waitSeconds,
    });
  }

  cancel(): CommandReply {
    if (!this.#job) {
      return { ok: true }; // Somebody else was faster
    }
    this.#end(false, 'Cancelled', true);
    return { ok: true };
  }

  /**
   * Somebody sent the robot somewhere on the Map screen. That can only happen while the job waits,
   * because Go is refused during a trip. Driving and Cancel on the Map screen are noticed without this.
   */
  personTookOver(): void {
    if (this.#job) {
      this.#end(false, 'Ended, because somebody sent the robot elsewhere');
    }
  }

  setGoHome(on: boolean, minutes: number): CommandReply {
    this.#goHome = { on, minutes };
    // It counts from when it is switched on.
    this.#lastActivity = performance.now();
    console.log(
      on
        ? `Going home after ${minutes} minutes without driving.`
        : 'No longer going home when idle.',
    );
    this.#publish();
    return { ok: true };
  }

  close(): void {
    clearInterval(this.#timer);
    clearTimeout(this.#waitTimer);
    this.#robot.off('commanded', this.#onCommanded);
    this.#state.off('change', this.#onChange);
    // Navigation.close() cancels a trip that is on its way.
    this.#job = undefined;
  }

  /** Why no job may start now, if it may not. */
  #cannotStart(): string | undefined {
    const { map, position, navigation } = this.#state.get();
    if (!this.#state.canMove()) {
      return 'The robot is stopped or not answering';
    }
    if (map.loaded?.name == null || isReplacingMap(map)) {
      return 'Load a saved map first';
    }
    if (!position) {
      return "The robot doesn't know where it is";
    }
    if (this.#isDriving()) {
      return 'Somebody is driving the robot';
    }
    if (isNavigating(navigation)) {
      return 'The robot is already going somewhere';
    }
    return undefined;
  }

  /** The waypoints of the map that is loaded now. */
  #places(): { map: string; names: string[]; at: Map<string, Pose> } {
    const loaded = this.#state.get().map.loaded?.name ?? null;
    const waypoints = this.#waypoints.waypoints;
    const places =
      waypoints && waypoints.map === loaded ? (waypoints.places ?? []) : [];
    return {
      map: loaded ?? '',
      names: places.map(({ name }) => name),
      at: new Map(places.map(({ name, position }) => [name, position])),
    };
  }

  #begin(
    job: Pick<Running, 'kind' | 'map' | 'places' | 'repeat' | 'waitSeconds'>,
  ): CommandReply {
    this.#job = {
      ...job,
      status: 'going',
      place: '',
      previous: null,
      step: -1,
      lap: 1,
      waitUntil: null,
      tripInFlight: false,
    };
    const before = this.#lastJob;
    const reply = this.#next();
    if (reply.ok) {
      console.log(`Job ${job.kind} started.`);
    } else if (job.kind !== 'goHome') {
      // It never started, and the page shows the reason beside Start.
      this.#lastJob = before;
      this.#publish();
    }
    return reply;
  }

  /** Go on to the next place. */
  #next(): CommandReply {
    const job = this.#job;
    if (!job) {
      return { ok: true };
    }
    const { names, at } = this.#places();
    const place = this.#choose(job, names, at);
    if (place === undefined) {
      return this.#finish(job, names);
    }
    const goal = at.get(place);
    if (!goal) {
      return this.#fail('The waypoint has gone');
    }
    job.place = place;
    job.status = 'going';
    job.waitUntil = null;
    const reply = this.#navigation.goForJob(goal, (end) =>
      this.#arrived(job, end),
    );
    if (!reply.ok) {
      return this.#fail(reply.reason);
    }
    job.tripInFlight = true;
    this.#publish();
    return reply;
  }

  /** The next place, or undefined if the job is done. */
  #choose(
    job: Running,
    names: string[],
    at: Map<string, Pose>,
  ): string | undefined {
    if (job.kind === 'goHome') {
      return job.step < 0 ? ((job.step = 0), HOME) : undefined;
    }
    if (job.kind === 'wander') {
      const position = this.#state.get().position;
      const others = names.filter((name) => name !== job.previous);
      // Also leave out places where it is now.
      const away = others.filter((name) => {
        const pose = at.get(name);
        return !position || !pose || apart(pose, position) > NEAR_M;
      });
      const choices = away.length > 0 ? away : others;
      if (names.length < 2 || choices.length === 0) {
        return undefined;
      }
      job.step += 1;
      return choices[Math.floor(this.#random() * choices.length)];
    }
    // A patrol skips places that were deleted meanwhile.
    for (let tries = 0; tries < job.places.length; tries++) {
      job.step += 1;
      if (job.step >= job.places.length) {
        if (!job.repeat) {
          return undefined;
        }
        job.step = 0;
        job.lap += 1;
      }
      const name = job.places[job.step];
      if (name !== undefined && names.includes(name)) {
        return name;
      }
    }
    return undefined;
  }

  /** There is no next place. */
  #finish(job: Running, names: string[]): CommandReply {
    switch (job.kind) {
      case 'goHome':
        return this.#done(`Arrived at ${HOME}`);
      case 'wander':
        return this.#fail(
          names.length < 2
            ? 'Ended, because the map has fewer than 2 waypoints now'
            : 'Ended, because there is nowhere else to go',
        );
      case 'patrol':
        return job.previous !== null && !job.repeat
          ? this.#done('Patrol done')
          : this.#fail('Ended, because its waypoints are gone');
    }
  }

  #arrived(job: Running, end: TripEnd): void {
    if (this.#job !== job) {
      return; // It had ended already
    }
    job.tripInFlight = false;
    if (end.status === 'cancelled') {
      this.#end(false, 'Ended, because the trip was cancelled');
      return;
    }
    if (end.status === 'failed') {
      this.#end(
        false,
        `Ended, because the trip to ${job.place} failed${end.reason ? `: ${end.reason}` : ''}`,
      );
      return;
    }
    job.previous = job.place;
    const last =
      job.kind === 'goHome' ||
      (job.kind === 'patrol' &&
        !job.repeat &&
        job.step >= job.places.length - 1);
    if (last) {
      void this.#next();
      return;
    }
    job.status = 'waiting';
    job.waitUntil = performance.now() + job.waitSeconds * 1000;
    this.#publish();
    this.#waitTimer = setTimeout(() => {
      if (this.#job === job) {
        void this.#next();
      }
    }, job.waitSeconds * 1000);
  }

  #done(text: string): CommandReply {
    this.#end(true, text);
    return { ok: true };
  }

  #fail(reason: string): CommandReply {
    this.#end(false, reason, true);
    return refuse(reason);
  }

  #end(ok: boolean, text: string, cancelTrip = false): void {
    const job = this.#job;
    if (!job) {
      return;
    }
    this.#job = undefined;
    clearTimeout(this.#waitTimer);
    if (cancelTrip && job.tripInFlight) {
      void this.#navigation.cancel();
    }
    if (job.kind === 'goHome' && !ok && this.#goHome.on) {
      // It would only try again and again.
      this.#goHome = { ...this.#goHome, on: false };
      text += '. Go home when idle is switched off';
    }
    this.#lastJob = { kind: job.kind, ok, text, at: performance.now() };
    this.#lastActivity = performance.now();
    console.log(`Job ${job.kind}: ${text}`);
    this.#publish();
  }

  #check(): void {
    const job = this.#job;
    const now = performance.now();
    if (!this.#state.canMove() || this.#isDriving()) {
      this.#lastActivity = now;
    }
    if (job) {
      const { map } = this.#state.get();
      if (!this.#state.canMove()) {
        // Navigation cancels the trip itself.
        this.#end(false, 'Ended, because the robot stopped');
      } else if (this.#isDriving()) {
        // So does Drive.
        this.#end(false, 'Ended, because somebody drove the robot');
      } else if (map.loaded?.name !== job.map || isReplacingMap(map)) {
        this.#end(false, 'Ended, because the map was changed', true);
      }
    } else if (this.#goHome.on && this.#shouldGoHome(now)) {
      this.#begin({
        kind: 'goHome',
        map: this.#places().map,
        places: [],
        repeat: false,
        waitSeconds: 0,
      });
    }
    this.#publish();
  }

  #shouldGoHome(now: number): boolean {
    if (isNavigating(this.#state.get().navigation)) {
      this.#lastActivity = now;
      return false;
    }
    if (now - this.#lastActivity < this.#goHome.minutes * 60_000) {
      return false;
    }
    if (!this.#mayGoHome()) {
      this.#lastActivity = now; // It counts from when it could go
      return false;
    }
    return true;
  }

  /** Everything but the time allows going home. */
  #mayGoHome(): boolean {
    const home = this.#places().at.get(HOME);
    const { position } = this.#state.get();
    return (
      !this.#job &&
      this.#cannotStart() === undefined &&
      home !== undefined &&
      position !== null &&
      apart(home, position) > NEAR_M
    );
  }

  #goHomeView(): GoHome {
    return {
      ...this.#goHome,
      startsAt:
        this.#goHome.on && this.#mayGoHome()
          ? this.#lastActivity + this.#goHome.minutes * 60_000
          : null,
    };
  }

  #view(): Job | null {
    const job = this.#job;
    if (!job || job.place === '') {
      return null;
    }
    return {
      kind: job.kind,
      status: job.status,
      place: job.place,
      waitUntil: job.waitUntil,
      step: Math.max(job.step, 0),
      steps: job.kind === 'patrol' ? job.places.length : null,
      lap: job.lap,
    };
  }

  #publish(): void {
    const job = this.#view();
    const goHome = this.#goHomeView();
    const key = JSON.stringify({
      job,
      lastJob: this.#lastJob,
      goHome: {
        ...goHome,
        startsAt:
          goHome.startsAt === null ? null : Math.round(goHome.startsAt / 1000),
      },
    });
    if (key !== this.#published) {
      this.#published = key;
      this.#state.setJob(job, this.#lastJob, goHome);
    }
  }
}
