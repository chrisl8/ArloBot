import {
  compose,
  poseSchema,
  UNKNOWN_CELL,
  type GridMap,
  type Path,
  type Pose,
  type SensorReadings,
} from '@robot-web/shared';
import { z } from 'zod';
import type { Transform } from './PositionTracker.ts';
import type { LoadedMap } from './RobotAdapter.ts';

// The parts of ROS messages that we use, and what we make of them.

const MAX_POINTS = 360;

const timeSchema = z
  .object({ sec: z.number(), nanosec: z.number() })
  .transform(({ sec, nanosec }) => sec * 1000 + nanosec / 1e6);

const quaternionSchema = z.object({
  x: z.number(),
  y: z.number(),
  z: z.number(),
  w: z.number(),
});

/** The turn to the left. The robot never leans, and nothing on it is upside down. */
const toHeading = ({ x, y, z, w }: z.infer<typeof quaternionSchema>) =>
  Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));

export const transformsSchema = z
  .object({
    transforms: z.array(
      z.object({
        header: z.object({ stamp: timeSchema, frame_id: z.string() }),
        child_frame_id: z.string(),
        transform: z.object({
          translation: z.object({ x: z.number(), y: z.number() }),
          rotation: quaternionSchema,
        }),
      }),
    ),
  })
  .transform(({ transforms }) =>
    transforms.map(({ header, child_frame_id, transform }): Transform => ({
      parent: header.frame_id,
      child: child_frame_id,
      time: header.stamp,
      pose: {
        x: transform.translation.x,
        y: transform.translation.y,
        heading: toHeading(transform.rotation),
      },
    })),
  );

/** The bytes of a tf2_msgs/msg/TFMessage, as ROS sends them (CDR). */
function readTransforms(bytes: Uint8Array): z.input<typeof transformsSchema> {
  const littleEndian = bytes[1] === 1;
  // After 4 bytes about the format. Each number begins at a multiple of its size.
  const view = new DataView(
    bytes.buffer,
    bytes.byteOffset + 4,
    bytes.byteLength - 4,
  );
  let offset = 0;
  const next = (size: number) => {
    const start = Math.ceil(offset / size) * size;
    offset = start + size;
    return start;
  };
  const int = () => view.getInt32(next(4), littleEndian);
  const uint = () => view.getUint32(next(4), littleEndian);
  const double = () => view.getFloat64(next(8), littleEndian);
  const string = () => {
    const length = uint();
    const start = 4 + offset;
    offset += length;
    // The last byte is a zero.
    return Buffer.from(bytes.subarray(start, start + length - 1)).toString();
  };
  const vector = () => ({ x: double(), y: double(), z: double() });
  const transforms = [];
  for (let left = uint(); left > 0; left -= 1) {
    transforms.push({
      header: { stamp: { sec: int(), nanosec: uint() }, frame_id: string() },
      child_frame_id: string(),
      transform: {
        translation: vector(),
        rotation: { ...vector(), w: double() },
      },
    });
  }
  return { transforms };
}

/**
 * For /tf, which has about 60 messages a second.
 * rclnodejs needs several times longer to unpack them, which is a lot on a Pi.
 */
export const rawTransformsSchema = z
  .instanceof(Uint8Array)
  .transform((bytes, context) => {
    try {
      return readTransforms(bytes);
    } catch (error) {
      context.addIssue(`Unable to read it: ${String(error)}`);
      return z.NEVER;
    }
  })
  .pipe(transformsSchema);

export const occupancyGridSchema = z
  .object({
    info: z.object({
      resolution: z.number().positive(),
      width: z.int().positive(),
      height: z.int().positive(),
      origin: z.object({
        position: z.object({ x: z.number(), y: z.number() }),
      }),
    }),
    data: z.instanceof(Int8Array),
  })
  .refine(({ info, data }) => data.length === info.width * info.height, {
    error: 'The number of cells is wrong',
  })
  .transform(({ info, data }): GridMap => ({
    width: info.width,
    height: info.height,
    resolution: info.resolution,
    x: info.origin.position.x,
    y: info.origin.position.y,
    cells: Uint8Array.from(data, (cell) => (cell < 0 ? UNKNOWN_CELL : cell)),
  }));

export const laserScanSchema = z.object({
  header: z.object({ stamp: timeSchema, frame_id: z.string() }),
  angle_min: z.number(),
  angle_increment: z.number(),
  range_min: z.number(),
  range_max: z.number(),
  ranges: z.instanceof(Float32Array),
});

/** The points as seen from the robot, which has the lidar at the given place. */
export function toPoints(
  scan: z.infer<typeof laserScanSchema>,
  lidar: Pose,
): number[] {
  const points: number[] = [];
  const step = Math.ceil(scan.ranges.length / MAX_POINTS);
  for (let i = 0; i < scan.ranges.length; i += step) {
    const range = scan.ranges[i] ?? NaN;
    // No echo is infinity, zero or not a number.
    if (range >= scan.range_min && range <= scan.range_max && range > 0) {
      const angle = scan.angle_min + i * scan.angle_increment;
      const { x, y } = compose(lidar, {
        x: range * Math.cos(angle),
        y: range * Math.sin(angle),
        heading: 0,
      });
      points.push(x, y);
    }
  }
  return points;
}

export const planSchema = z
  .object({
    poses: z.array(
      z.object({
        pose: z.object({
          position: z.object({ x: z.number(), y: z.number() }),
        }),
      }),
    ),
  })
  .transform(({ poses }): Path => {
    const step = Math.ceil(poses.length / MAX_POINTS);
    return poses
      .filter((_, i) => i % step === 0 || i === poses.length - 1)
      .flatMap(({ pose: { position } }) => [position.x, position.y]);
  });

/** Whether any goal was accepted, is being followed or is being cancelled. */
export const goalStatusSchema = z
  .object({ status_list: z.array(z.object({ status: z.number() })) })
  .transform(({ status_list }) =>
    status_list.some(({ status }) => [1, 2, 3].includes(status)),
  );

/** rclnodejs gives a Uint8Array for uint8[]. */
const bytesSchema = z
  .union([z.instanceof(Uint8Array), z.array(z.int().min(0).max(255))])
  .transform((bytes) => Array.from(bytes));

/** arlobot_interfaces/msg/ArloSensors */
export const arloSensorsSchema = z
  .object({
    stamp: timeSchema,
    ping: bytesSchema,
    ir: bytesSchema,
    floor: bytesSchema,
    buttons: bytesSchema,
    leds: bytesSchema,
  })
  .transform(({ stamp, ...readings }): SensorReadings => ({
    time: stamp,
    ...readings,
  }));

export const feedbackSchema = z.object({ distance_remaining: z.number() });

export const navigationResultSchema = z.object({
  error_code: z.number().catch(0),
  error_msg: z.string().catch(''),
});

/** From nav2_msgs: 100 and up is following the path, 200 and up is planning it. */
const failures: Record<number, string> = {
  102: 'Nav2 lost the position of the robot',
  104: 'something was in the way for too long',
  105: 'the robot could not move on',
  106: 'there was no safe way to go on',
  202: "Nav2 doesn't know where the robot is",
  203: 'the robot is outside the map',
  204: 'that place is outside the map',
  205: 'the robot is too close to an obstacle',
  206: 'there is an obstacle at that place',
  207: 'planning took too long',
  208: 'there is no way to get there',
};

export const failureText = ({
  error_code,
  error_msg,
}: z.infer<typeof navigationResultSchema>): string =>
  failures[error_code] ??
  (error_msg || (error_code ? `Nav2 error ${error_code}` : 'Nav2 gave up'));

export const toGoal = ({ x, y, heading }: Pose) => ({
  pose: {
    // No time means the newest position.
    header: { stamp: { sec: 0, nanosec: 0 }, frame_id: 'map' },
    pose: {
      position: { x, y, z: 0 },
      orientation: {
        x: 0,
        y: 0,
        z: Math.sin(heading / 2),
        w: Math.cos(heading / 2),
      },
    },
  },
  behavior_tree: '',
});

const loadedMapSchema: z.ZodType<LoadedMap> = z.object({
  name: z.string().nullable(),
  mode: z.enum(['mapping', 'using']),
  start: poseSchema,
});

/** slam_toolbox starts with a new map, and with an empty parameter. */
export function parseLoadedMap(note: string): LoadedMap {
  try {
    return loadedMapSchema.parse(JSON.parse(note));
  } catch {
    return {
      name: null,
      mode: 'mapping',
      start: { x: 0, y: 0, heading: 0 },
    };
  }
}
