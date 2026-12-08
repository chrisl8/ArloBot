import type { CommandReply, Ros } from '@robot-web/shared';
import type { EmergencyStop } from './EmergencyStop.ts';
import type { RobotAdapter } from './RobotAdapter.ts';
import type { RosService, ServiceReport } from './RosService.ts';
import type { StateStore } from './StateStore.ts';

const READ_INTERVAL_MS = 2000;
const CHANGING_READ_INTERVAL_MS = 500;
/** ROS takes about 20 seconds to start. */
const START_TIMEOUT_MS = 60_000;
/** ROS can still list propeller_node for about 15 seconds if it didn't exit cleanly. */
const LEFTOVER_MS = 20_000;

const message = (error: unknown) =>
  error instanceof Error ? error.message : String(error);

/** Starts and stops ROS, and reports how that is going. */
export class RosControl {
  readonly #service: RosService;
  readonly #robot: RobotAdapter;
  readonly #state: StateStore;
  readonly #emergencyStop: EmergencyStop;
  #report: ServiceReport | null = null;
  #invocation: string | undefined;
  /** When we first saw this invocation. */
  #startTime = 0;
  /** propeller_node has appeared since then. */
  #appeared = false;
  #lastActiveTime = -Infinity;
  #timer: NodeJS.Timeout | undefined;
  #readCount = 0;
  #closed = false;
  readonly #update = () => this.#state.setRos(this.#ros());
  readonly #onConnection = (connected: boolean) => {
    this.#appeared ||= connected;
    this.#update();
  };

  constructor(
    service: RosService,
    robot: RobotAdapter,
    state: StateStore,
    emergencyStop: EmergencyStop,
  ) {
    this.#service = service;
    this.#robot = robot;
    this.#state = state;
    this.#emergencyStop = emergencyStop;
  }

  begin(): void {
    this.#appeared = this.#state.get().rosConnected;
    this.#robot.on('connection', this.#onConnection);
    void this.#read();
  }

  async start(): Promise<CommandReply> {
    const { status } = this.#ros();
    switch (status) {
      case null:
        return { ok: false, reason: 'The ROS service is not available' };
      case 'external':
        return {
          ok: false,
          reason: 'ROS is already running, but not as a service',
        };
      case 'stopping':
        return { ok: false, reason: 'ROS is still stopping' };
      case 'starting':
      case 'running':
      case 'notResponding':
        return { ok: true }; // Somebody else was faster
      case 'stopped':
      case 'failed':
    }
    try {
      await this.#service.start();
    } catch (error) {
      return { ok: false, reason: `ROS did not start: ${message(error)}` };
    } finally {
      void this.#read();
    }
    return { ok: true };
  }

  async stop(): Promise<CommandReply> {
    const { status } = this.#ros();
    switch (status) {
      case null:
        return { ok: false, reason: 'The ROS service is not available' };
      case 'external':
        return {
          ok: false,
          reason: 'ROS was not started as a service. Stop it with ros_kill.sh',
        };
      case 'stopped':
      case 'failed':
      case 'stopping':
        return { ok: true }; // Somebody else was faster
      case 'starting':
      case 'running':
      case 'notResponding':
    }
    // Stop the wheels first. This also makes the next start wait for Resume.
    const stopped = await this.#emergencyStop.stop();
    // If the robot doesn't answer, stopping ROS is the only way left to recover.
    try {
      await this.#service.stop();
    } catch (error) {
      return { ok: false, reason: `ROS did not stop: ${message(error)}` };
    } finally {
      void this.#read();
    }
    const warning = stopped.ok ? stopped.warning : stopped.reason;
    return warning === undefined ? { ok: true } : { ok: true, warning };
  }

  close(): void {
    this.#closed = true;
    clearTimeout(this.#timer);
    this.#robot.off('connection', this.#onConnection);
    this.#service.close();
  }

  async #read(): Promise<void> {
    clearTimeout(this.#timer);
    this.#readCount += 1;
    const thisRead = this.#readCount;
    const report = await this.#service.read();
    // A newer read has replaced this one, and will schedule the next.
    if (this.#closed || thisRead !== this.#readCount) {
      return;
    }
    const now = performance.now();
    if (report && report.invocation !== this.#invocation) {
      // If this is our first look, ROS may have been running for a long time.
      if (this.#invocation !== undefined) {
        this.#appeared = false;
      }
      this.#invocation = report.invocation;
      this.#startTime = now;
    }
    if (report?.state === 'active' || report?.state === 'stopping') {
      this.#lastActiveTime = now;
    }
    this.#report = report;
    this.#update();
    const { status } = this.#ros();
    this.#timer = setTimeout(
      () => void this.#read(),
      status === 'starting' || status === 'stopping'
        ? CHANGING_READ_INTERVAL_MS
        : READ_INTERVAL_MS,
    );
  }

  #ros(): Ros {
    if (!this.#report) {
      return { status: null, log: [] };
    }
    const { state, log } = this.#report;
    const { rosConnected } = this.#state.get();
    const now = performance.now();
    if (state === 'stopping') {
      return { status: 'stopping', log: [] };
    }
    if (state === 'active') {
      if (rosConnected) {
        return { status: 'running', log: [] };
      }
      return !this.#appeared && now - this.#startTime < START_TIMEOUT_MS
        ? { status: 'starting', log: [] }
        : { status: 'notResponding', log: [] };
    }
    if (rosConnected && now - this.#lastActiveTime > LEFTOVER_MS) {
      return { status: 'external', log: [] };
    }
    return { status: state, log };
  }
}
