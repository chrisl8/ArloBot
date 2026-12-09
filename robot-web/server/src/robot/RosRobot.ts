import { EventEmitter } from 'node:events';
import { arloStatusSchema } from '@robot-web/shared';
import { z } from 'zod';
import type {
  LoadedMap,
  NavigationResult,
  RobotAdapter,
  RobotEvents,
} from './RobotAdapter.ts';

const SERVICE_TIMEOUT_MS = 2000;
const CONNECTION_CHECK_MS = 500;
const STOP_TOPIC = '/emergency_stop_active';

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

export interface RosConnection {
  node: RosNode;
  /** Only the newest message, because old ones are worse than none. */
  latestOnly: object;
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

/** The real robot: propeller_node, twist_mux and Nav2. */
export class RosRobot
  extends EventEmitter<RobotEvents>
  implements RobotAdapter
{
  readonly simulated = false;
  readonly #ros: RosConnection;
  readonly #emergencyStop: RosClient;
  readonly #cancelGoal: RosClient;
  readonly #velocity: { publish(message: object): void };
  /** Topics that sent something invalid, so that each is only logged once. */
  readonly #invalid = new Set<string>();
  #connected = false;
  #timer: NodeJS.Timeout | undefined;

  constructor(ros: RosConnection) {
    super();
    this.#ros = ros;
    const { node, latestOnly } = ros;
    this.#emergencyStop = node.createClient(
      'std_srvs/srv/SetBool',
      '/emergency_stop',
    );
    this.#cancelGoal = node.createClient(
      'action_msgs/srv/CancelGoal',
      '/navigate_to_pose/_action/cancel_goal',
    );
    // twist_mux prefers this to Nav2 until 0.5 seconds after the last message.
    this.#velocity = node.createPublisher(
      'geometry_msgs/msg/Twist',
      '/tab_vel',
      latestOnly,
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
    this.#subscribe('std_msgs/msg/Bool', STOP_TOPIC, boolSchema, ({ data }) =>
      this.emit('stopActive', data),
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
    if (!this.#cancelGoal.isServiceServerAvailable()) {
      return; // Without Nav2 there is nothing to cancel.
    }
    // All zeros means every goal. Any answer will do, as having no goals can count as an error.
    await this.#cancelGoal.sendRequestAsync(
      {
        goal_info: {
          goal_id: { uuid: new Uint8Array(16) },
          stamp: { sec: 0, nanosec: 0 },
        },
      },
      { timeout: SERVICE_TIMEOUT_MS },
    );
  }

  navigate(): Promise<NavigationResult> {
    return Promise.reject(new Error('not available yet'));
  }

  getLoadedMap(): Promise<LoadedMap> {
    return Promise.reject(new Error('not available yet'));
  }

  setLoadedMap(): Promise<void> {
    return Promise.reject(new Error('not available yet'));
  }

  saveMap(): Promise<void> {
    return Promise.reject(new Error('not available yet'));
  }

  loadMap(): Promise<void> {
    return Promise.reject(new Error('not available yet'));
  }

  newMap(): Promise<void> {
    return Promise.reject(new Error('not available yet'));
  }

  watchMap(): void {
    // Not connected to the map yet.
  }

  /**
   * Looks for propeller_node itself and not for its messages. If it hangs, ROS is still running,
   * and the page must say that the robot isn't answering.
   */
  #checkConnection(): void {
    const connected = this.#ros.node.countPublishers(STOP_TOPIC) > 0;
    if (connected !== this.#connected) {
      this.#connected = connected;
      this.emit('connection', connected);
    }
  }

  #subscribe<T>(
    type: string,
    topic: string,
    schema: z.ZodType<T>,
    handle: (message: T) => void,
  ): void {
    this.#ros.node.createSubscription(
      type,
      topic,
      this.#ros.latestOnly,
      (raw) => {
        const message = schema.safeParse(raw);
        if (message.success) {
          handle(message.data);
        } else if (!this.#invalid.has(topic)) {
          this.#invalid.add(topic);
          console.error(`Ignoring invalid ${topic}:`, message.error);
        }
      },
    );
  }
}
