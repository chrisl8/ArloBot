import {
  isReplacingMap,
  type CommandReply,
  type NavigateCommand,
  type NavigationState,
  type Pose,
} from '@robot-web/shared';
import type { NavigationResult, RobotAdapter } from './RobotAdapter.ts';
import type { StateStore } from './StateStore.ts';

/** Go must be based on a state that the browser received this recently. */
const MAX_STATE_AGE_MS = 2000;
const REPEAT_CANCEL_MS = 1000;

const message = (error: unknown) =>
  error instanceof Error ? error.message : String(error);

const refuse = (reason: string): CommandReply => ({ ok: false, reason });

/** How a trip ended. */
export type TripEnd = NavigationState & {
  status: 'arrived' | 'cancelled' | 'failed';
};

interface Trip {
  goal: Pose;
  onEnd?: (end: TripEnd) => void;
  accepted: boolean;
  cancelled: boolean;
  distance: number | null;
}

/**
 * Sends the robot to places on the map, one at a time.
 * A trip goes on without the browser that started it, but a goal is never sent twice.
 * It ends for good as soon as the robot may not move.
 */
export class Navigation {
  readonly #robot: RobotAdapter;
  readonly #state: StateStore;
  readonly #isDriving: () => boolean;
  #trip: Trip | undefined;
  /** How the last trip ended. */
  #last: NavigationState | null = null;
  /** Nav2 has a goal, which can also come from somebody else, or from before this server started. */
  #active = false;
  #repeatTimer: NodeJS.Timeout | undefined;

  constructor(
    robot: RobotAdapter,
    state: StateStore,
    isDriving: () => boolean,
  ) {
    this.#robot = robot;
    this.#state = state;
    this.#isDriving = isDriving;
    robot.on('navigating', (active) => {
      this.#active = active;
      this.#publish();
    });
    state.on('change', () => this.#check());
  }

  go({ goal, stateTime }: NavigateCommand): CommandReply {
    if (!this.#state.canMove()) {
      return refuse('The robot is stopped or not answering');
    }
    const age = this.#state.get().time - stateTime;
    if (age < 0 || age > MAX_STATE_AGE_MS) {
      return refuse('The connection is too slow. Press Go again');
    }
    return this.#begin(goal);
  }

  /**
   * A goal from a job, which somebody started on the page. No browser sent it, so its state can't be old.
   * `onEnd` is called once, when the trip is over for certain, unless this server stops first.
   */
  goForJob(goal: Pose, onEnd: (end: TripEnd) => void): CommandReply {
    return this.#begin(goal, onEnd);
  }

  #begin(goal: Pose, onEnd?: (end: TripEnd) => void): CommandReply {
    if (!this.#state.canMove()) {
      return refuse('The robot is stopped or not answering');
    }
    const { position, map } = this.#state.get();
    if (this.#isDriving()) {
      return refuse('Somebody is driving the robot');
    }
    if (this.#trip || this.#active) {
      return refuse('The robot is already going somewhere');
    }
    if (isReplacingMap(map)) {
      return refuse('The map is being replaced');
    }
    if (!position) {
      return refuse("The robot doesn't know where it is");
    }
    const trip: Trip = {
      goal,
      onEnd,
      accepted: false,
      cancelled: false,
      distance: null,
    };
    this.#trip = trip;
    this.#publish();
    void this.#follow(trip);
    return { ok: true };
  }

  /** Also cancels goals that are not ours. */
  async cancel(): Promise<CommandReply> {
    this.#markCancelled();
    try {
      await this.#robot.cancelNavigation();
      return { ok: true };
    } catch (error) {
      console.error(`Unable to cancel navigation: ${message(error)}`);
      return refuse(
        `Navigation did not answer, so press STOP: ${message(error)}`,
      );
    }
  }

  /** Ends our own trip, because nobody could see it any more. */
  async close(): Promise<void> {
    const ended = this.#trip && this.cancel();
    this.#trip = undefined;
    clearInterval(this.#repeatTimer);
    await ended;
  }

  async #follow(trip: Trip): Promise<void> {
    let result: NavigationResult;
    try {
      result = await this.#robot.navigate(trip.goal, {
        accepted: () => {
          trip.accepted = true;
          this.#publish();
          // The first cancel may have come too early for Nav2 to know this goal.
          if (trip.cancelled) {
            this.#sendCancel();
          }
        },
        distance: (distance) => {
          trip.distance = distance;
          this.#publish();
        },
      });
    } catch (error) {
      result = { status: 'failed', reason: message(error) };
    }
    this.#end(trip, result);
  }

  #end(trip: Trip, result: NavigationResult): void {
    if (this.#trip !== trip) {
      return;
    }
    this.#trip = undefined;
    clearInterval(this.#repeatTimer);
    const cancelled = trip.cancelled && result.status !== 'arrived';
    const end: TripEnd = {
      goal: trip.goal,
      status: cancelled ? 'cancelled' : result.status,
      distance: null,
      reason: cancelled ? null : (result.reason ?? null),
    };
    this.#last = end;
    this.#publish();
    trip.onEnd?.(end);
  }

  #check(): void {
    if (!this.#state.get().rosConnected) {
      this.#active = false;
      if (this.#trip) {
        this.#end(this.#trip, { status: 'failed', reason: 'ROS has stopped' });
      }
    } else if (this.#trip && !this.#trip.cancelled && !this.#state.canMove()) {
      this.#markCancelled();
      // This can run in the middle of a STOP, which must be sent first.
      queueMicrotask(() => this.#sendCancel());
    }
  }

  /** Only a trip that is over for certain makes room for the next, so this can be repeated. */
  #markCancelled(): void {
    if (this.#trip && !this.#trip.cancelled) {
      this.#trip.cancelled = true;
      this.#repeatTimer = setInterval(
        () => this.#sendCancel(),
        REPEAT_CANCEL_MS,
      );
      this.#publish();
    }
  }

  #sendCancel(): void {
    this.#robot.cancelNavigation().catch((error: unknown) => {
      console.error(`Unable to cancel navigation: ${message(error)}`);
    });
  }

  #publish(): void {
    this.#state.setNavigation(this.#view());
  }

  #view(): NavigationState | null {
    const trip = this.#trip;
    if (trip) {
      return {
        goal: trip.goal,
        status: trip.cancelled
          ? 'cancelling'
          : trip.accepted
            ? 'going'
            : 'starting',
        distance: trip.distance,
        reason: null,
      };
    }
    if (this.#active) {
      return { goal: null, status: 'going', distance: null, reason: null };
    }
    return this.#last;
  }
}
