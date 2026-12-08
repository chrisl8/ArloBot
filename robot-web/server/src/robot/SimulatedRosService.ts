import type { RosService, ServiceReport } from './RosService.ts';
import type { SimulatedRobot } from './SimulatedRobot.ts';

const START_MS = 1000;
const SLOW_START_MS = 10_000;
const STOP_MS = 1000;

/** Starts and stops the simulated robot's ROS. */
export class SimulatedRosService implements RosService {
  readonly #robot: SimulatedRobot;
  #changing: 'starting' | 'stopping' | undefined;
  #failed = false;
  #starts = 0;
  #timer: NodeJS.Timeout | undefined;

  constructor(robot: SimulatedRobot) {
    this.#robot = robot;
  }

  read(): Promise<ServiceReport> {
    return Promise.resolve(this.#report());
  }

  start(): Promise<void> {
    this.#start();
    return Promise.resolve();
  }

  stop(): Promise<void> {
    this.#change('stopping', STOP_MS, () =>
      this.#robot.control({ ros: false }),
    );
    return Promise.resolve();
  }

  close(): void {
    clearTimeout(this.#timer);
  }

  #report(): ServiceReport {
    const report = { invocation: String(this.#starts), log: [] };
    if (this.#changing === 'stopping') {
      return { ...report, state: 'stopping' };
    }
    if (this.#changing === 'starting' || this.#robot.controls.ros) {
      return { ...report, state: 'active' };
    }
    if (this.#failed) {
      return {
        ...report,
        state: 'failed',
        log: [
          'Checking all configured devices to make sure they are available, attempt 1',
          'RPLIDAR missing!',
          'ERROR: Hardware failed to come on line:',
        ],
      };
    }
    return { ...report, state: 'stopped' };
  }

  #start(): void {
    if (this.#changing || this.#robot.controls.ros) {
      return;
    }
    this.#starts += 1;
    this.#failed = false;
    const { slowStart } = this.#robot.controls;
    this.#change('starting', slowStart ? SLOW_START_MS : START_MS, () => {
      this.#failed = this.#robot.controls.failStart;
      if (!this.#failed) {
        this.#robot.control({ ros: true });
      }
    });
  }

  #change(
    changing: 'starting' | 'stopping',
    duration: number,
    finish: () => void,
  ): void {
    clearTimeout(this.#timer);
    this.#changing = changing;
    this.#timer = setTimeout(() => {
      this.#changing = undefined;
      finish();
    }, duration);
  }
}
