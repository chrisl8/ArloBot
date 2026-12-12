import { EventEmitter } from 'node:events';
import { readFileSync, writeFileSync } from 'node:fs';
import {
  compose,
  inverse,
  normalizeAngle,
  poseSchema,
  type IgnoredSensors,
  type Pose,
  type SensorLayout,
  type SensorReadings,
  type Speed,
  type SimulatorControls,
} from '@robot-web/shared';
import type {
  LoadedMap,
  NavigationProgress,
  NavigationResult,
  RobotAdapter,
  RobotEvents,
} from './RobotAdapter.ts';
import { sensorLayout } from './sensorLayout.ts';
import {
  hasRoom,
  planPath,
  scanHouse,
  sensorDistance,
} from './simulatedHouse.ts';
import { SimulatedMap } from './SimulatedMap.ts';
import type { StopFile } from './StopFile.ts';

const TICK_MS = 100;
const STOP_REPORT_MS = 1000;
const MAP_REPORT_MS = 1000;
const SERVICE_TIMEOUT_MS = 2000;
/** The same as VELOCITY_COMMAND_TIMEOUT in propeller_node.py */
const VELOCITY_COMMAND_TIMEOUT_MS = 500;
/** How long twist_mux prefers the web joystick over Nav2 after its last command. */
const JOYSTICK_TIMEOUT_MS = 500;
const DRIVE_SPEED = 0.3;
const TURN_SPEED = 1;
const PLAN_MS = 300;
const PATH_REPORT_MS = 1000;
/** How close to the goal counts as there, in metres and radians. */
const GOAL_TOLERANCE = 0.1;
/** The robot steers for the point of the path that is this far ahead. */
const LOOKAHEAD = 0.3;

/** slam_toolbox corrects a position that is wrong by less than this, in metres and radians. */
const MAX_CORRECTION = 0.25;
const MAX_TURN_CORRECTION = 0.35;
const SLAM_ANSWER_MS = 300;

/** What the board reads, in cm. */
const PING_MAX = 255;
const IR_MAX = 50;
/** An unconnected PING sensor read this on twoflower. */
const STUCK_READING = 21;
/** A cliff sensor on a floor. */
const FLOOR_BELOW = 12;
/** Radians a second, as twoflower's gyro does when it is bad. */
const GYRO_DRIFT = 0.005;
const toRadians = (degrees: number) => (degrees * Math.PI) / 180;

/** A goal that was set on the page, with places in the house. */
interface Trip {
  goal: Pose;
  path: Pose[];
  progress: NavigationProgress;
  finish: (result: NavigationResult) => void;
}

const distanceBetween = (a: Pose, b: Pose) => Math.hypot(a.x - b.x, a.y - b.y);

const noAnswer = () =>
  new Promise<never>((_resolve, reject) => {
    setTimeout(() => reject(new Error('no answer')), SERVICE_TIMEOUT_MS);
  });

/** Copies how propeller_node.py and Nav2 behave, including when they go wrong. */
export class SimulatedRobot
  extends EventEmitter<RobotEvents>
  implements RobotAdapter
{
  readonly simulated = true;
  readonly #stopFile: StopFile;
  #controls: SimulatorControls = {
    driving: false,
    navigating: false,
    ros: true,
    slowStart: false,
    failStart: false,
    silent: false,
    ignoreStop: false,
    navigationSilent: false,
    noPath: false,
    batteryLow: false,
    obstacle: false,
    lidarSilent: false,
    failSave: false,
    failLoad: false,
    stuckSensor: false,
    noisySensor: false,
    buttonHeld: false,
    gyroDrift: false,
  };
  #timer: NodeJS.Timeout | undefined;
  #latched = false;
  #speed = { linear: 0, angular: 0 };
  #lastCommandTime = 0;
  #lastJoystickTime = 0;
  #lastStopReport = 0;
  #lastMapReport = 0;
  #lastPathReport = 0;
  #trip: Trip | undefined;
  #reportedNavigating = false;
  #watchingMap = false;
  #watchingSensors = false;
  readonly #layout: SensorLayout;
  /** As asked with setLed. */
  #leds: number[];
  #gyroError = 0;
  /** Where the robot really is in the house. */
  #place: Pose = { x: 0, y: 0, heading: 0 };
  /** Where the robot was when ROS started, which is where its odometry begins. */
  #odometryPlace: Pose = this.#place;
  /** Where the robot believes that zero on the map is in the house. */
  #mapPlace: Pose = this.#place;
  #loadedMap: LoadedMap = {
    name: null,
    mode: 'mapping',
    start: { x: 0, y: 0, heading: 0 },
  };
  #map = new SimulatedMap();
  /** False while the map is only used. */
  #mapping = true;

  constructor(stopFile: StopFile, layout: SensorLayout = sensorLayout) {
    super();
    this.#stopFile = stopFile;
    this.#layout = layout;
    this.#leds = layout.leds.map(() => 0);
  }

  get controls(): SimulatorControls {
    return { ...this.#controls };
  }

  start(): void {
    this.#timer = setInterval(() => this.#tick(), TICK_MS);
    this.#startRos();
  }

  close(): void {
    clearInterval(this.#timer);
    this.removeAllListeners();
  }

  control(changes: Partial<SimulatorControls>): void {
    const rosWasRunning = this.#controls.ros;
    this.#controls = { ...this.#controls, ...changes };
    if (rosWasRunning && !this.#controls.ros) {
      this.#halt();
      this.#controls.navigating = false;
      this.#endTrip({ status: 'failed', reason: 'ROS has stopped' });
      this.#reportNavigating();
      this.emit('connection', false);
    } else if (!rosWasRunning && this.#controls.ros) {
      this.#startRos();
    }
    this.#reportNavigating();
  }

  drive(linear: number, angular: number): void {
    this.#lastJoystickTime = Date.now();
    this.#handleVelocity(linear, angular);
  }

  async setEmergencyStop(active: boolean): Promise<void> {
    if (!this.#controls.ros) {
      throw new Error('ROS is not running');
    }
    if (this.#controls.silent) {
      return noAnswer();
    }
    if (!active || !this.#controls.ignoreStop) {
      this.#latched = active;
      this.#halt(); // Releasing also stops, so the robot waits for a new command.
    }
    this.#reportStop();
  }

  async cancelNavigation(): Promise<void> {
    if (!this.#controls.ros) {
      throw new Error('ROS is not running');
    }
    if (this.#controls.navigationSilent) {
      return noAnswer();
    }
    this.#controls.navigating = false;
    this.#endTrip({ status: 'cancelled' });
    this.#reportNavigating();
  }

  async navigate(
    goal: Pose,
    progress: NavigationProgress,
  ): Promise<NavigationResult> {
    if (!this.#controls.ros) {
      throw new Error('ROS is not running');
    }
    if (this.#controls.navigationSilent) {
      return noAnswer();
    }
    const houseGoal = compose(this.#mapPlace, goal);
    await new Promise((resolve) => setTimeout(resolve, PLAN_MS));
    if (!this.#controls.ros) {
      throw new Error('ROS has stopped');
    }
    return new Promise((finish) => {
      this.#trip = { goal: houseGoal, path: [], progress, finish };
      this.#lastPathReport = 0;
      progress.accepted();
      const path = this.#controls.noPath
        ? undefined
        : planPath(this.#place, houseGoal);
      if (!path) {
        this.#endTrip({
          status: 'failed',
          reason: 'There is no way to get there',
        });
      } else if (this.#trip) {
        this.#trip.path = path;
      }
      this.#reportNavigating();
    });
  }

  getLoadedMap(): Promise<LoadedMap> {
    return this.#controls.ros
      ? Promise.resolve(this.#loadedMap)
      : Promise.reject(new Error('ROS is not running'));
  }

  setLoadedMap(map: LoadedMap): Promise<void> {
    if (!this.#controls.ros) {
      return Promise.reject(new Error('ROS is not running'));
    }
    this.#loadedMap = map;
    return Promise.resolve();
  }

  async saveMap(file: string): Promise<void> {
    await this.#slamAnswer();
    // The real one also only pretends to save while it doesn't change the map.
    if (!this.#controls.failSave && this.#mapping) {
      writeFileSync(`${file}.data`, this.#map.cells);
      writeFileSync(`${file}.posegraph`, JSON.stringify(this.#mapPlace));
    }
  }

  async loadMap(
    file: string,
    mode: LoadedMap['mode'],
    position: Pose,
  ): Promise<void> {
    await this.#slamAnswer();
    this.#mapping = mode === 'mapping';
    if (this.#controls.failLoad) {
      return;
    }
    const mapPlace = poseSchema.parse(
      JSON.parse(readFileSync(`${file}.posegraph`, 'utf8')),
    );
    this.#map = new SimulatedMap(readFileSync(`${file}.data`));
    const truth = compose(inverse(mapPlace), this.#place);
    const corrected =
      distanceBetween(truth, position) < MAX_CORRECTION &&
      Math.abs(normalizeAngle(truth.heading - position.heading)) <
        MAX_TURN_CORRECTION;
    this.#mapPlace = corrected
      ? mapPlace
      : compose(this.#place, inverse(position));
    this.#lastMapReport = 0;
  }

  async newMap(): Promise<void> {
    await this.#slamAnswer();
    this.#beginMap();
  }

  watchMap(watching: boolean): void {
    this.#watchingMap = watching;
    this.#lastMapReport = 0;
  }

  watchSensors(watching: boolean): void {
    this.#watchingSensors = watching;
  }

  async getIgnoredSensors(): Promise<IgnoredSensors> {
    if (!this.#controls.ros) {
      throw new Error('propeller_node is not running');
    }
    if (this.#controls.silent) {
      return noAnswer();
    }
    return {
      proximity: false,
      cliff: false,
      ir: false,
      floor: false,
      pluggedIn: false,
    };
  }

  async setLed(led: number, on: boolean): Promise<void> {
    if (!this.#controls.ros) {
      throw new Error('propeller_node is not running');
    }
    if (this.#controls.silent) {
      return noAnswer();
    }
    this.#leds[led] = on ? 1 : 0;
  }

  async #slamAnswer(): Promise<void> {
    await new Promise((resolve) => setTimeout(resolve, SLAM_ANSWER_MS));
    if (!this.#controls.ros) {
      throw new Error('ROS is not running');
    }
  }

  /** Like slam_toolbox, use the odometry as the first position. */
  #beginMap(): void {
    this.#mapPlace = this.#odometryPlace;
    this.#map = new SimulatedMap();
    this.#mapping = true;
    this.#lastMapReport = 0;
  }

  #startRos(): void {
    this.#odometryPlace = this.#place;
    this.#gyroError = 0;
    this.#loadedMap = {
      name: null,
      mode: 'mapping',
      start: { x: 0, y: 0, heading: 0 },
    };
    this.#beginMap();
    // Like propeller_node, start stopped if a stop was saved.
    this.#latched = this.#stopFile.exists();
    this.#halt();
    this.emit('connection', true);
    this.#tick();
    if (!this.#controls.silent) {
      this.#reportStop();
    }
  }

  #endTrip(result: NavigationResult): void {
    const trip = this.#trip;
    this.#trip = undefined;
    if (trip) {
      this.#halt();
      trip.finish(result);
    }
  }

  #reportNavigating(): void {
    const navigating = this.#controls.navigating || this.#trip !== undefined;
    if (navigating !== this.#reportedNavigating) {
      this.#reportedNavigating = navigating;
      this.emit('navigating', navigating);
    }
  }

  /** What Nav2 does. Returns the speed that it asks for. */
  #followPath({ goal, path, progress }: Trip): Speed {
    const place = this.#place;
    const toMapPose = (pose: Pose) => compose(inverse(this.#mapPlace), pose);
    const left = distanceBetween(place, goal);
    if (path.length <= 1 && left < GOAL_TOLERANCE) {
      const turn = normalizeAngle(goal.heading - place.heading);
      if (Math.abs(turn) < GOAL_TOLERANCE) {
        this.#endTrip({ status: 'arrived' });
        this.#reportNavigating();
        return { linear: 0, angular: 0 };
      }
      return { linear: 0, angular: Math.sign(turn) * TURN_SPEED };
    }
    while (path[0] && path.length > 1) {
      if (distanceBetween(place, path[0]) > LOOKAHEAD) {
        break;
      }
      path.shift();
    }
    let length = 0;
    let previous = place;
    for (const point of path) {
      length += distanceBetween(previous, point);
      previous = point;
    }
    progress.distance(length);
    if (
      this.#watchingMap &&
      Date.now() - this.#lastPathReport >= PATH_REPORT_MS
    ) {
      this.#lastPathReport = Date.now();
      this.emit(
        'path',
        [place, ...path].map(toMapPose).flatMap(({ x, y }) => [x, y]),
      );
    }
    const target = path[0] ?? goal;
    const turn = normalizeAngle(
      Math.atan2(target.y - place.y, target.x - place.x) - place.heading,
    );
    return {
      linear: Math.abs(turn) > 0.5 ? 0 : Math.min(DRIVE_SPEED, left * 2),
      angular: Math.max(-TURN_SPEED, Math.min(TURN_SPEED, turn * 3)),
    };
  }

  /** What propeller_node does with /cmd_vel */
  #handleVelocity(linear: number, angular: number): void {
    const { ros, silent, obstacle } = this.#controls;
    if (!ros || silent) {
      return;
    }
    // twist_mux passes it on even while the robot is stopped.
    this.emit('commanded');
    if (this.#latched) {
      return;
    }
    this.#lastCommandTime = Date.now();
    this.#speed = { linear: obstacle ? Math.min(linear, 0) : linear, angular };
  }

  #halt(): void {
    this.#speed = { linear: 0, angular: 0 };
  }

  #reportStop(): void {
    this.#lastStopReport = Date.now();
    this.emit('stopActive', this.#latched);
  }

  /** Against a wall the wheels turn, but the robot stays where it is. */
  #move(): void {
    const seconds = TICK_MS / 1000;
    const place = compose(this.#place, {
      x: this.#speed.linear * seconds,
      y: 0,
      heading: this.#speed.angular * seconds,
    });
    this.#place = hasRoom(place)
      ? place
      : { ...this.#place, heading: place.heading };
  }

  /** What slam_toolbox does */
  #useLidar(): void {
    this.emit('lidar', !this.#controls.lidarSilent);
    if (this.#controls.lidarSilent) {
      return;
    }
    const position = compose(inverse(this.#mapPlace), this.#place);
    this.emit('position', position);
    const mapping = this.#mapping && this.#map.needs(position);
    if (!mapping && !this.#watchingMap) {
      return;
    }
    const points = scanHouse(this.#place);
    if (mapping) {
      this.#map.add(position, points);
    }
    if (this.#watchingMap) {
      this.emit('scan', { position, points });
      if (Date.now() - this.#lastMapReport >= MAP_REPORT_MS) {
        this.#lastMapReport = Date.now();
        this.emit('map', this.#map.toGridMap());
      }
    }
  }

  /** What the board reads from where the robot is. */
  #readSensors(): SensorReadings {
    const { obstacle, stuckSensor, noisySensor, buttonHeld } = this.#controls;
    const read = (angle: number | null, max: number) =>
      angle === null
        ? FLOOR_BELOW
        : sensorDistance(this.#place, toRadians(angle), max);
    const ping = this.#layout.ping.map(({ angle }) => read(angle, PING_MAX));
    const ir = this.#layout.ir.map(({ angle }) => read(angle, IR_MAX));
    if (obstacle) {
      ping[2] = 6;
      ir[2] = 6;
    }
    if (stuckSensor) {
      ping[3] = STUCK_READING;
    }
    if (noisySensor) {
      ir[1] = Math.floor(Math.random() * IR_MAX);
    }
    return {
      time: Date.now(),
      ping,
      ir,
      floor: this.#layout.floor.map(() => 1),
      buttons: this.#layout.buttons.map((_button, index) =>
        buttonHeld && index === 0 ? 1 : 0,
      ),
      // ROSInterfaceForArloBot.c: running, escaping, safe forward, slowing down, safe back.
      leds: this.#layout.leds.map(({ setByBoard }, index) =>
        setByBoard
          ? ([1, 0, obstacle ? 0 : 1, 0, 1][index] ?? 0)
          : (this.#leds[index] ?? 0),
      ),
    };
  }

  #tick(): void {
    const { ros, silent, driving, navigating, batteryLow, obstacle } =
      this.#controls;
    if (!ros || silent) {
      return;
    }
    const joystickActive =
      Date.now() - this.#lastJoystickTime < JOYSTICK_TIMEOUT_MS;
    if ((driving || navigating) && !joystickActive) {
      this.#handleVelocity(DRIVE_SPEED, 0);
    } else if (this.#trip && !joystickActive) {
      const { linear, angular } = this.#followPath(this.#trip);
      this.#handleVelocity(linear, angular);
    }
    if (Date.now() - this.#lastCommandTime > VELOCITY_COMMAND_TIMEOUT_MS) {
      this.#halt();
    }
    this.#move();
    this.#useLidar();
    if (this.#controls.gyroDrift) {
      this.#gyroError += (GYRO_DRIFT * TICK_MS) / 1000;
    }
    if (this.#watchingSensors) {
      this.emit('sensors', this.#readSensors());
    }
    const heading = normalizeAngle(
      this.#place.heading - this.#odometryPlace.heading,
    );
    this.emit('speed', { ...this.#speed });
    this.emit('status', {
      safe_to_proceed: !obstacle,
      safe_to_recede: true,
      escaping: false,
      abd_speed_limit: 100,
      abd_reverse_speed_limit: 100,
      heading,
      gyro_heading: normalizeAngle(heading + this.#gyroError),
      min_distance_sensor: obstacle ? 2 : 0,
      left_motor_power: true,
      right_motor_power: true,
      robot_battery_level: batteryLow ? 11.2 : 13.2,
      robot_battery_low: batteryLow,
      cliff: false,
      floor_obstacle: false,
    });
    if (Date.now() - this.#lastStopReport >= STOP_REPORT_MS) {
      this.#reportStop();
    }
  }
}
