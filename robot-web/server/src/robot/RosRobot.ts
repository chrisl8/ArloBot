import { EventEmitter } from 'node:events';
import {
  arloStatusSchema,
  type IgnoredSensors,
  type Pose,
} from '@robot-web/shared';
import { z } from 'zod';
import { PositionTracker } from './PositionTracker.ts';
import type {
  LoadedMap,
  NavigationProgress,
  NavigationResult,
  RobotAdapter,
  RobotEvents,
} from './RobotAdapter.ts';
import {
  arloSensorsSchema,
  failureText,
  feedbackSchema,
  goalStatusSchema,
  laserScanSchema,
  navigationResultSchema,
  occupancyGridSchema,
  parseLoadedMap,
  planSchema,
  rawTransformsSchema,
  toGoal,
  toPoints,
  transformsSchema,
} from './rosMessages.ts';

const SERVICE_TIMEOUT_MS = 2000;
const CONNECTION_CHECK_MS = 500;
const STOP_TOPIC = '/emergency_stop_active';
const GOAL_STATUS_TOPIC = '/navigate_to_pose/_action/status';
const SCAN_TOPIC = '/scan';
/** How long rplidar_node may take to appear after propeller_node. */
const LIDAR_START_MS = 20_000;
const GOAL_TIMEOUT_MS = 5000;
/** Large maps can take a while on a Pi. */
const MAP_FILE_TIMEOUT_MS = 30_000;
/** slam_toolbox only uses this when it starts, so it has room for our note. */
const NOTE_PARAMETER = 'map_file_name';
const PARAMETER_STRING = 4;
const START_AT_GIVEN_POSE = 2;
const LOCALIZE_AT_POSE = 3;

/** The parts of rclnodejs that we use. It is only installed on the robot, so its own types are not here. */
export interface RosNode {
  createSubscription(
    type: string,
    topic: string,
    options: object,
    callback: (message: unknown) => void,
  ): unknown;
  createPublisher(
    type: string,
    topic: string,
    options: object,
  ): { publish(message: object): void };
  createClient(type: string, service: string): RosClient;
  destroySubscription(subscription: unknown): void;
  countPublishers(topic: string): number;
  spin(): void;
}

export interface RosClient {
  isServiceServerAvailable(): boolean;
  /** Rejects after the timeout. */
  sendRequestAsync(
    request: object,
    options: { timeout: number },
  ): Promise<unknown>;
}

export interface RosGoalHandle {
  isAccepted(): boolean;
  isSucceeded(): boolean;
  isCanceled(): boolean;
  /** Resolves when the goal is over. */
  getResult(): Promise<unknown>;
  cancelGoal(): Promise<unknown>;
}

export interface RosActionClient {
  isActionServerAvailable(): boolean;
  /** Never rejects if there is no answer. */
  sendGoal(
    goal: object,
    onFeedback: (feedback: unknown) => void,
  ): Promise<RosGoalHandle>;
}

export interface RosConnection {
  node: RosNode;
  createActionClient(type: string, name: string): RosActionClient;
  /** How messages are delivered. */
  qos: {
    /** Only the newest message, because old ones are worse than none. */
    latestOnly: object;
    /** The same, and also the last one from before we listened. */
    keptByPublisher: object;
    /** Every message, as they are about different things. Not unpacked, but as bytes. */
    rawTransforms: object;
    /** Every message, also those from before we listened. */
    staticTransforms: object;
    /** Messages may be lost. */
    sensor: object;
  };
  shutdown(): void;
}

const boolSchema = z.object({ data: z.boolean() });
const setBoolReplySchema = z.object({
  success: z.boolean(),
  message: z.string(),
});
const odometrySchema = z.object({
  twist: z.object({
    twist: z.object({
      linear: z.object({ x: z.number() }),
      angular: z.object({ z: z.number() }),
    }),
  }),
});

const parametersSchema = z.object({
  values: z.array(z.object({ string_value: z.string() })),
});
const PARAMETER_BOOL = 1;
const boolParametersSchema = z.object({
  values: z.array(
    z
      .object({ type: z.number(), bool_value: z.boolean() })
      .transform(({ type, bool_value }) =>
        type === PARAMETER_BOOL ? bool_value : null,
      ),
  ),
});
/** propeller_node's parameters, in the order of IgnoredSensors. */
const ignoreParameters = [
  'ignoreProximity',
  'ignoreCliffSensors',
  'ignoreIRSensors',
  'ignoreFloorSensors',
  'pluggedIn',
];
const setParametersReplySchema = z.object({
  results: z.array(z.object({ successful: z.boolean(), reason: z.string() })),
});
const saveReplySchema = z.object({ result: z.number() });

/** The real robot: propeller_node, twist_mux, slam_toolbox and Nav2. */
export class RosRobot
  extends EventEmitter<RobotEvents>
  implements RobotAdapter
{
  readonly simulated = false;
  readonly #ros: RosConnection;
  readonly #emergencyStop: RosClient;
  readonly #cancelGoal: RosClient;
  readonly #cancelControllerGoal: RosClient;
  readonly #velocity: { publish(message: object): void };
  readonly #navigator: RosActionClient;
  readonly #getParameters: RosClient;
  readonly #setParameters: RosClient;
  readonly #serialize: RosClient;
  readonly #deserialize: RosClient;
  readonly #setLocalizing: RosClient;
  readonly #reset: RosClient;
  readonly #clearCostmaps: RosClient[];
  readonly #propellerParameters: RosClient;
  readonly #toggleLed: RosClient;
  #sensorSubscription: unknown;
  readonly #tracker = new PositionTracker();
  #mapSubscriptions: unknown[] = [];
  /** Called when Nav2 disappears. */
  readonly #navigatorGone = new Set<() => void>();
  #navigating = false;
  /** Topics that sent something invalid, so that each is only logged once. */
  readonly #invalid = new Set<string>();
  #connected = false;
  #lidar: boolean | null = null;
  /** Since when the lidar has been missing while connected. */
  #lidarMissingSince: number | null = null;
  #timer: NodeJS.Timeout | undefined;

  constructor(ros: RosConnection) {
    super();
    this.#ros = ros;
    const { node, qos } = ros;
    this.#emergencyStop = node.createClient(
      'std_srvs/srv/SetBool',
      '/emergency_stop',
    );
    this.#cancelGoal = node.createClient(
      'action_msgs/srv/CancelGoal',
      '/navigate_to_pose/_action/cancel_goal',
    );
    // The controller drives each part of a trip, as a goal of its own.
    this.#cancelControllerGoal = node.createClient(
      'action_msgs/srv/CancelGoal',
      '/follow_path/_action/cancel_goal',
    );
    // twist_mux prefers this to Nav2 until 0.5 seconds after the last message.
    this.#velocity = node.createPublisher(
      'geometry_msgs/msg/Twist',
      '/tab_vel',
      qos.latestOnly,
    );
    this.#navigator = ros.createActionClient(
      'nav2_msgs/action/NavigateToPose',
      '/navigate_to_pose',
    );
    const slam = (type: string, service: string) =>
      node.createClient(type, `/slam_toolbox/${service}`);
    this.#getParameters = slam(
      'rcl_interfaces/srv/GetParameters',
      'get_parameters',
    );
    this.#setParameters = slam(
      'rcl_interfaces/srv/SetParameters',
      'set_parameters',
    );
    this.#serialize = slam(
      'slam_toolbox/srv/SerializePoseGraph',
      'serialize_map',
    );
    this.#deserialize = slam(
      'slam_toolbox/srv/DeserializePoseGraph',
      'deserialize_map',
    );
    this.#setLocalizing = slam('std_srvs/srv/SetBool', 'set_localization_mode');
    this.#reset = slam('slam_toolbox/srv/Reset', 'reset');
    this.#clearCostmaps = ['global', 'local'].map((name) =>
      node.createClient(
        'nav2_msgs/srv/ClearEntireCostmap',
        `/${name}_costmap/clear_entirely_${name}_costmap`,
      ),
    );
    this.#propellerParameters = node.createClient(
      'rcl_interfaces/srv/GetParameters',
      '/arlobot/get_parameters',
    );
    this.#toggleLed = node.createClient(
      'arlobot_interfaces/srv/ToggleLED',
      '/ToggleLED',
    );
  }

  start(): void {
    this.#subscribe(
      'arlobot_interfaces/msg/ArloStatus',
      '/arlo_status',
      arloStatusSchema,
      (status) => this.emit('status', status),
    );
    this.#subscribe(
      'nav_msgs/msg/Odometry',
      '/odom',
      odometrySchema,
      ({ twist: { twist } }) =>
        this.emit('speed', {
          linear: twist.linear.x,
          angular: twist.angular.z,
        }),
    );
    // What twist_mux passes on, from every source of speeds.
    this.#subscribe('geometry_msgs/msg/Twist', '/cmd_vel', z.unknown(), () =>
      this.emit('commanded'),
    );
    this.#subscribe('std_msgs/msg/Bool', STOP_TOPIC, boolSchema, ({ data }) =>
      this.emit('stopActive', data),
    );
    const { qos } = this.#ros;
    this.#subscribe(
      'tf2_msgs/msg/TFMessage',
      '/tf_static',
      transformsSchema,
      (transforms) => this.#tracker.addStatic(transforms),
      qos.staticTransforms,
    );
    this.#subscribe(
      'tf2_msgs/msg/TFMessage',
      '/tf',
      rawTransformsSchema,
      (transforms) => {
        const position = this.#tracker.add(transforms)
          ? this.#tracker.position()
          : null;
        if (position) {
          this.emit('position', position);
        }
      },
      qos.rawTransforms,
    );
    this.#subscribe(
      'action_msgs/msg/GoalStatusArray',
      GOAL_STATUS_TOPIC,
      goalStatusSchema,
      (active) => this.#setNavigating(active),
      qos.keptByPublisher,
    );
    this.#ros.node.spin();
    this.#checkConnection();
    this.#timer = setInterval(
      () => this.#checkConnection(),
      CONNECTION_CHECK_MS,
    );
  }

  close(): void {
    clearInterval(this.#timer);
    this.removeAllListeners();
    this.#ros.shutdown();
  }

  async setEmergencyStop(active: boolean): Promise<void> {
    if (!this.#emergencyStop.isServiceServerAvailable()) {
      throw new Error('ROS is not running');
    }
    const reply = setBoolReplySchema.parse(
      await this.#emergencyStop.sendRequestAsync(
        { data: active },
        { timeout: SERVICE_TIMEOUT_MS },
      ),
    );
    if (!reply.success) {
      throw new Error(reply.message || 'the robot refused');
    }
  }

  drive(linear: number, angular: number): void {
    this.#velocity.publish({
      linear: { x: linear, y: 0, z: 0 },
      angular: { x: 0, y: 0, z: angular },
    });
  }

  async cancelNavigation(): Promise<void> {
    await Promise.all([
      cancelEveryGoal(this.#cancelGoal),
      cancelEveryGoal(this.#cancelControllerGoal),
    ]);
  }

  async navigate(
    goal: Pose,
    progress: NavigationProgress,
  ): Promise<NavigationResult> {
    if (!this.#navigator.isActionServerAvailable()) {
      throw new Error('Nav2 is not running');
    }
    let expired = false;
    const answer = this.#navigator
      .sendGoal(toGoal(goal), (raw) => {
        const feedback = feedbackSchema.safeParse(raw);
        if (feedback.success && !expired) {
          progress.distance(feedback.data.distance_remaining);
        }
      })
      .then((handle) => {
        if (expired && handle.isAccepted()) {
          // Nobody is waiting for this goal any more, so the robot must not go there.
          handle.cancelGoal().catch(console.error);
        }
        return handle;
      });
    const handle = await this.#orGone(answer, GOAL_TIMEOUT_MS).catch(
      (error: unknown) => {
        expired = true;
        throw error;
      },
    );
    if (!handle.isAccepted()) {
      throw new Error('Nav2 refused the goal. It may still be starting');
    }
    progress.accepted();
    const result = navigationResultSchema.parse(
      await this.#orGone(handle.getResult()),
    );
    if (handle.isSucceeded()) {
      return { status: 'arrived' };
    }
    if (handle.isCanceled()) {
      return { status: 'cancelled' };
    }
    // bt_navigator can give up on a trip that the controller goes on driving.
    await cancelEveryGoal(this.#cancelControllerGoal).catch(
      (error: unknown) => {
        console.error('Unable to cancel the goal of the controller:', error);
      },
    );
    return { status: 'failed', reason: failureText(result) };
  }

  async getLoadedMap(): Promise<LoadedMap> {
    const { values } = parametersSchema.parse(
      await this.#callSlam(this.#getParameters, { names: [NOTE_PARAMETER] }),
    );
    return parseLoadedMap(values[0]?.string_value ?? '');
  }

  async setLoadedMap(map: LoadedMap): Promise<void> {
    const { results } = setParametersReplySchema.parse(
      await this.#callSlam(this.#setParameters, {
        parameters: [
          {
            name: NOTE_PARAMETER,
            value: {
              type: PARAMETER_STRING,
              bool_value: false,
              integer_value: 0n,
              double_value: 0,
              string_value: JSON.stringify(map),
              byte_array_value: [],
              bool_array_value: [],
              integer_array_value: [],
              double_array_value: [],
              string_array_value: [],
            },
          },
        ],
      }),
    );
    if (!results[0]?.successful) {
      throw new Error(results[0]?.reason || 'slam_toolbox refused');
    }
  }

  async saveMap(file: string): Promise<void> {
    const { result } = saveReplySchema.parse(
      await this.#callSlam(
        this.#serialize,
        { filename: file },
        MAP_FILE_TIMEOUT_MS,
      ),
    );
    if (result !== 0) {
      throw new Error('slam_toolbox was not able to write the map');
    }
  }

  async loadMap(
    file: string,
    mode: LoadedMap['mode'],
    { x, y, heading }: Pose,
  ): Promise<void> {
    const localize = mode === 'using';
    await this.#callSlam(this.#setLocalizing, { data: localize });
    await this.#callSlam(
      this.#deserialize,
      {
        filename: file,
        match_type: localize ? LOCALIZE_AT_POSE : START_AT_GIVEN_POSE,
        initial_pose: { x, y, theta: heading },
      },
      MAP_FILE_TIMEOUT_MS,
    );
    await this.#afterNewMap();
  }

  async newMap(): Promise<void> {
    await this.#callSlam(this.#setLocalizing, { data: false });
    await this.#callSlam(
      this.#reset,
      { pause_new_measurements: false },
      MAP_FILE_TIMEOUT_MS,
    );
    await this.#afterNewMap();
  }

  watchMap(watching: boolean): void {
    for (const subscription of this.#mapSubscriptions.splice(0)) {
      this.#ros.node.destroySubscription(subscription);
    }
    if (!watching) {
      return;
    }
    const { qos } = this.#ros;
    this.#mapSubscriptions.push(
      this.#subscribe(
        'nav_msgs/msg/OccupancyGrid',
        '/map',
        occupancyGridSchema,
        (map) => this.emit('map', map),
        qos.keptByPublisher,
      ),
      this.#subscribe(
        'sensor_msgs/msg/LaserScan',
        '/scan',
        laserScanSchema,
        (scan) => {
          const position = this.#tracker.positionAt(scan.header.stamp);
          const lidar = this.#tracker.partOfRobot(scan.header.frame_id);
          if (position && lidar) {
            this.emit('scan', { position, points: toPoints(scan, lidar) });
          }
        },
        qos.sensor,
      ),
      this.#subscribe('nav_msgs/msg/Path', '/plan', planSchema, (path) =>
        this.emit('path', path),
      ),
    );
  }

  watchSensors(watching: boolean): void {
    if (this.#sensorSubscription !== undefined) {
      this.#ros.node.destroySubscription(this.#sensorSubscription);
      this.#sensorSubscription = undefined;
    }
    if (watching) {
      this.#sensorSubscription = this.#subscribe(
        'arlobot_interfaces/msg/ArloSensors',
        '/arlo_sensors',
        arloSensorsSchema,
        (readings) => this.emit('sensors', readings),
      );
    }
  }

  async getIgnoredSensors(): Promise<IgnoredSensors> {
    if (!this.#propellerParameters.isServiceServerAvailable()) {
      throw new Error('propeller_node is not running');
    }
    const { values } = boolParametersSchema.parse(
      await this.#propellerParameters.sendRequestAsync(
        { names: ignoreParameters },
        { timeout: SERVICE_TIMEOUT_MS },
      ),
    );
    const [proximity, cliff, ir, floor, pluggedIn] = values;
    if (
      proximity == null ||
      cliff == null ||
      ir == null ||
      floor == null ||
      pluggedIn == null
    ) {
      throw new Error('propeller_node did not give all its settings');
    }
    return { proximity, cliff, ir, floor, pluggedIn };
  }

  async setLed(led: number, on: boolean): Promise<void> {
    if (!this.#toggleLed.isServiceServerAvailable()) {
      throw new Error('propeller_node is not running');
    }
    await this.#toggleLed.sendRequestAsync(
      { led, state: on },
      { timeout: SERVICE_TIMEOUT_MS },
    );
  }

  async #callSlam(
    client: RosClient,
    request: object,
    timeout = SERVICE_TIMEOUT_MS,
  ): Promise<unknown> {
    if (!client.isServiceServerAvailable()) {
      throw new Error('slam_toolbox is not running');
    }
    return client.sendRequestAsync(request, { timeout });
  }

  async #afterNewMap(): Promise<void> {
    this.#tracker.forgetMap();
    for (const costmap of this.#clearCostmaps) {
      if (costmap.isServiceServerAvailable()) {
        // The map is there, so this is not a reason to say that it failed.
        await costmap
          .sendRequestAsync({ request: {} }, { timeout: SERVICE_TIMEOUT_MS })
          .catch((error: unknown) => {
            console.error('Unable to clear the obstacles of Nav2:', error);
          });
      }
    }
  }

  /** Rejects if Nav2 disappears first, or after the time limit, because rclnodejs would wait forever. */
  async #orGone<T>(answer: Promise<T>, timeout?: number): Promise<T> {
    let timer: NodeJS.Timeout | undefined;
    let gone: () => void = () => {};
    try {
      return await Promise.race([
        answer,
        new Promise<never>((_resolve, reject) => {
          gone = () => reject(new Error('Nav2 has stopped'));
          this.#navigatorGone.add(gone);
          if (timeout !== undefined) {
            timer = setTimeout(
              () => reject(new Error('Nav2 did not answer')),
              timeout,
            );
          }
        }),
      ]);
    } finally {
      clearTimeout(timer);
      this.#navigatorGone.delete(gone);
    }
  }

  #setNavigating(active: boolean): void {
    if (active !== this.#navigating) {
      this.#navigating = active;
      this.emit('navigating', active);
    }
  }

  /**
   * Looks for propeller_node itself and not for its messages. If it hangs, ROS is still running,
   * and the page must say that the robot isn't answering.
   */
  #checkConnection(): void {
    const connected = this.#ros.node.countPublishers(STOP_TOPIC) > 0;
    if (connected !== this.#connected) {
      this.#connected = connected;
      if (!connected) {
        this.#tracker.forget();
      }
      this.emit('connection', connected);
      if (connected && this.#navigating) {
        // Nav2 only reports changes, and this was forgotten with the connection.
        this.emit('navigating', true);
      }
    }
    this.#checkLidar();
    if (this.#ros.node.countPublishers(GOAL_STATUS_TOPIC) === 0) {
      for (const gone of this.#navigatorGone) {
        gone();
      }
      this.#setNavigating(false);
    }
  }

  /** rplidar_node exits when the lidar fails to start, so it is enough to look for the node. */
  #checkLidar(): void {
    if (!this.#connected) {
      this.#lidar = null;
      this.#lidarMissingSince = null;
      return;
    }
    if (this.#ros.node.countPublishers(SCAN_TOPIC) > 0) {
      this.#lidarMissingSince = null;
      this.#setLidar(true);
      return;
    }
    this.#lidarMissingSince ??= Date.now();
    // Once it was there, it is gone. Before that, it may still be starting.
    if (
      this.#lidar === true ||
      Date.now() - this.#lidarMissingSince >= LIDAR_START_MS
    ) {
      this.#setLidar(false);
    }
  }

  #setLidar(running: boolean): void {
    if (running !== this.#lidar) {
      this.#lidar = running;
      this.emit('lidar', running);
    }
  }

  #subscribe<T>(
    type: string,
    topic: string,
    schema: z.ZodType<T>,
    handle: (message: T) => void,
    qos = this.#ros.qos.latestOnly,
  ): unknown {
    return this.#ros.node.createSubscription(type, topic, qos, (raw) => {
      const message = schema.safeParse(raw);
      if (message.success) {
        handle(message.data);
      } else if (!this.#invalid.has(topic)) {
        this.#invalid.add(topic);
        console.error(`Ignoring invalid ${topic}:`, message.error);
      }
    });
  }
}

/** All zeros means every goal. Any answer will do, as having no goals can count as an error. */
async function cancelEveryGoal(client: RosClient): Promise<void> {
  if (!client.isServiceServerAvailable()) {
    return; // Without Nav2 there is nothing to cancel.
  }
  await client.sendRequestAsync(
    {
      goal_info: {
        goal_id: { uuid: new Uint8Array(16) },
        stamp: { sec: 0, nanosec: 0 },
      },
    },
    { timeout: SERVICE_TIMEOUT_MS },
  );
}
