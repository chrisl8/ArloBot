import { createRequire } from 'node:module';
import { join } from 'node:path';
import type { RosActionClient, RosConnection, RosNode } from './RosRobot.ts';

/** It has its own folder and lockfile, because it can only be installed where ROS is. */
const rosFolder = join(import.meta.dirname, '../../../ros');

interface Rclnodejs {
  init(): Promise<void>;
  removeSignalHandlers(): void;
  createNode(name: string): RosNode;
  shutdown(): void;
  QoS: {
    new (
      history: number,
      depth: number,
      reliability: number,
      durability: number,
    ): object;
    HistoryPolicy: { RMW_QOS_POLICY_HISTORY_KEEP_LAST: number };
    ReliabilityPolicy: {
      RMW_QOS_POLICY_RELIABILITY_RELIABLE: number;
      RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT: number;
    };
    DurabilityPolicy: {
      RMW_QOS_POLICY_DURABILITY_VOLATILE: number;
      RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL: number;
    };
  };
  ActionClient: new (
    node: RosNode,
    type: string,
    name: string,
  ) => RosActionClient;
}

export async function connectToRos(): Promise<RosConnection> {
  if (!process.env.AMENT_PREFIX_PATH) {
    throw new Error(
      'ROS is not set up in this terminal. Use scripts/start_robot_web.sh',
    );
  }
  let rcl: Rclnodejs;
  try {
    rcl = createRequire(join(rosFolder, 'package.json'))(
      'rclnodejs',
    ) as Rclnodejs;
  } catch (cause) {
    throw new Error(
      `Unable to load rclnodejs. Install it in ${rosFolder}, as described in the README`,
      { cause },
    );
  }
  await rcl.init();
  // We stop the robot first when asked to exit, which needs ROS.
  rcl.removeSignalHandlers();

  const { QoS } = rcl;
  const { RMW_QOS_POLICY_HISTORY_KEEP_LAST: last } = QoS.HistoryPolicy;
  const {
    RMW_QOS_POLICY_RELIABILITY_RELIABLE: reliable,
    RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT: bestEffort,
  } = QoS.ReliabilityPolicy;
  const {
    RMW_QOS_POLICY_DURABILITY_VOLATILE: volatile,
    RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL: kept,
  } = QoS.DurabilityPolicy;
  const node = rcl.createNode('robot_web');
  return {
    node,
    createActionClient: (type, name) => new rcl.ActionClient(node, type, name),
    qos: {
      // propeller_node keeps its last stop state for new listeners, but that could be old.
      latestOnly: { qos: new QoS(last, 1, reliable, volatile) },
      keptByPublisher: { qos: new QoS(last, 1, reliable, kept) },
      rawTransforms: {
        qos: new QoS(last, 100, reliable, volatile),
        isRaw: true,
      },
      staticTransforms: { qos: new QoS(last, 100, reliable, kept) },
      sensor: { qos: new QoS(last, 1, bestEffort, volatile) },
    },
    shutdown: () => rcl.shutdown(),
  };
}
