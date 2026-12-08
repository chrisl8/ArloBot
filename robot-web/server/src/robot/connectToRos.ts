import { createRequire } from 'node:module';
import { join } from 'node:path';
import type { RosConnection, RosNode } from './RosRobot.ts';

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
    ReliabilityPolicy: { RMW_QOS_POLICY_RELIABILITY_RELIABLE: number };
    DurabilityPolicy: { RMW_QOS_POLICY_DURABILITY_VOLATILE: number };
  };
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
  return {
    node: rcl.createNode('robot_web'),
    latestOnly: {
      qos: new QoS(
        QoS.HistoryPolicy.RMW_QOS_POLICY_HISTORY_KEEP_LAST,
        1,
        QoS.ReliabilityPolicy.RMW_QOS_POLICY_RELIABILITY_RELIABLE,
        // propeller_node keeps its last stop state for new listeners, but that could be old.
        QoS.DurabilityPolicy.RMW_QOS_POLICY_DURABILITY_VOLATILE,
      ),
    },
    shutdown: () => rcl.shutdown(),
  };
}
