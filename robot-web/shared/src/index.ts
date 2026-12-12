import { z } from 'zod';
import type { Pose } from './geometry.ts';

export * from './geometry.ts';

// Everything that crosses between the server and the browser is defined here,
// and both ends check what they receive against it.

/** The fields of arlobot_interfaces/msg/ArloStatus, with the same names. */
export const arloStatusSchema = z.object({
  safe_to_proceed: z.boolean(),
  safe_to_recede: z.boolean(),
  escaping: z.boolean(),
  abd_speed_limit: z.number(),
  abd_reverse_speed_limit: z.number(),
  heading: z.number(),
  gyro_heading: z.number(),
  min_distance_sensor: z.number(),
  left_motor_power: z.boolean(),
  right_motor_power: z.boolean(),
  robot_battery_level: z.number(),
  robot_battery_low: z.boolean(),
  cliff: z.boolean(),
  floor_obstacle: z.boolean(),
});
export type ArloStatus = z.infer<typeof arloStatusSchema>;

export const speedSchema = z.object({
  /** m/s, positive is forward */
  linear: z.number(),
  /** rad/s, positive is left */
  angular: z.number(),
});
export type Speed = z.infer<typeof speedSchema>;

export const poseSchema: z.ZodType<Pose> = z.object({
  x: z.number(),
  y: z.number(),
  heading: z.number(),
});

/** Socket.io makes an ArrayBuffer of binary data in the browser, and a Buffer in Node. */
const bytesSchema = z.union([
  z.instanceof(Uint8Array),
  z.instanceof(ArrayBuffer).transform((buffer) => new Uint8Array(buffer)),
]);

export const UNKNOWN_CELL = 255;

export const gridMapSchema = z
  .object({
    /** In cells. */
    width: z.int().positive(),
    height: z.int().positive(),
    /** The size of a cell, in metres. */
    resolution: z.number().positive(),
    /** Where the corner of the first cell is. */
    x: z.number(),
    y: z.number(),
    /** Rows along x, lowest y first. 0 is free, 100 is occupied, or UNKNOWN_CELL. */
    cells: bytesSchema,
  })
  .refine(({ width, height, cells }) => cells.length === width * height, {
    error: 'The number of cells is wrong',
  });
export type GridMap = z.infer<typeof gridMapSchema>;

export const lidarScanSchema = z.object({
  /** Where the robot was on the map at the time. */
  position: poseSchema,
  /** x and y of each point in turn, as seen from the robot. */
  points: z.array(z.number()),
});
export type LidarScan = z.infer<typeof lidarScanSchema>;

/** The planned way to the goal: x and y of each point in turn. */
export const pathSchema = z.array(z.number());
export type Path = z.infer<typeof pathSchema>;

/** A byte, as the Propeller board sends sensor readings. */
const byteSchema = z.int().min(0).max(255);

/** Every reading from the Propeller board, unchanged (arlobot_interfaces/msg/ArloSensors). */
export const sensorReadingsSchema = z.object({
  /** When the robot measured them, in ms. */
  time: z.number(),
  /** cm */
  ping: z.array(byteSchema),
  /** cm. Some of these can be cliff sensors, which look at the floor. */
  ir: z.array(byteSchema),
  /** 0 means an obstacle. */
  floor: z.array(byteSchema),
  /** 1 if pressed since the last report. */
  buttons: z.array(byteSchema),
  /** 1 if on. */
  leds: z.array(byteSchema),
});
export type SensorReadings = z.infer<typeof sensorReadingsSchema>;

/** The sensor groups that ROS tells the board to ignore. */
export const ignoredSensorsSchema = z.object({
  /** All of them, including cliff and floor sensors. */
  proximity: z.boolean(),
  cliff: z.boolean(),
  ir: z.boolean(),
  floor: z.boolean(),
  /** The board won't move while it is plugged in. */
  pluggedIn: z.boolean(),
});
export type IgnoredSensors = z.infer<typeof ignoredSensorsSchema>;

export const distanceSensorSchema = z.object({
  name: z.string(),
  /** Where it points, in degrees. 0 is forward and 90 is left. Null for cliff sensors, which look down. */
  angle: z.number().nullable(),
  /** The board halts below this, in cm. Null if it doesn't use the sensor for that. */
  halt: z.int().nullable(),
  /** The board slows down below this, in cm. Null if it doesn't use the sensor for that. */
  slowDown: z.int().nullable(),
  /** A cliff sensor: the board halts above this, in cm. */
  cliff: z.int().nullable(),
});
export type DistanceSensor = z.infer<typeof distanceSensorSchema>;

/** What each reading means. It is copied from the firmware's settings for this robot. */
export const sensorLayoutSchema = z.object({
  ping: z.array(distanceSensorSchema),
  ir: z.array(distanceSensorSchema),
  floor: z.array(z.string()),
  buttons: z.array(z.string()),
  leds: z.array(
    z.object({
      name: z.string(),
      /** The board sets it all the time, so switching it does nothing. */
      setByBoard: z.boolean(),
    }),
  ),
});
export type SensorLayout = z.infer<typeof sensorLayoutSchema>;

/** For the Sensors screen. */
export const sensorReportSchema = z.object({
  layout: sensorLayoutSchema,
  /** Null while unknown. */
  readings: sensorReadingsSchema.nullable(),
  ignored: ignoredSensorsSchema.nullable(),
  /** How often each button was pressed since the server started, so that a skipped report loses none. */
  presses: z.array(z.int()),
});
export type SensorReport = z.infer<typeof sensorReportSchema>;

export const rosSchema = z.object({
  status: z
    .enum([
      'stopped',
      /** The service is running, but propeller_node isn't there yet. */
      'starting',
      'running',
      /** The service is running, but propeller_node never came or has gone. */
      'notResponding',
      'stopping',
      /** It ended with an error, and the log says why. */
      'failed',
      /** ROS is running, but not as the service, so it can't be stopped from here. */
      'external',
    ])
    .nullable(),
  /** The end of its log, only if it failed. */
  log: z.array(z.string()),
});
export type Ros = z.infer<typeof rosSchema>;

export const navigationSchema = z.object({
  /** Null if it was not set here, so that we don't know it. */
  goal: poseSchema.nullable(),
  status: z.enum([
    /** Nav2 has not accepted the goal yet. */
    'starting',
    'going',
    'cancelling',
    'arrived',
    'cancelled',
    'failed',
  ]),
  /** What is left of the way, in metres. */
  distance: z.number().nullable(),
  /** Why it failed. */
  reason: z.string().nullable(),
});
export type NavigationState = z.infer<typeof navigationSchema>;

/** The robot is on its way, or may be. */
export const isNavigating = (navigation: NavigationState | null): boolean =>
  navigation !== null &&
  ['starting', 'going', 'cancelling'].includes(navigation.status);

/** For maps and waypoints. They become file names, so only allow what is safe there. */
export const nameSchema = z
  .string()
  .max(50)
  .regex(/^[A-Za-z0-9_][A-Za-z0-9_-]*$/);

export const savedMapSchema = z.object({ name: nameSchema });
export type SavedMap = z.infer<typeof savedMapSchema>;

/** The waypoints of one saved map. */
export const mapWaypointsSchema = z.object({
  map: nameSchema,
  /** Null if they can't be read. */
  places: z
    .array(z.object({ name: nameSchema, position: poseSchema }))
    .nullable(),
});
export type MapWaypoints = z.infer<typeof mapWaypointsSchema>;

export const mapTaskSchema = z.enum([
  'saving',
  'loading',
  /** The user said where the robot is. */
  'positioning',
  /** Starting a new map. */
  'clearing',
]);
export type MapTask = z.infer<typeof mapTaskSchema>;

export const mapStatusSchema = z.object({
  /** Null while slam_toolbox doesn't say. */
  loaded: z
    .object({
      /** Null if it was never saved, or if loading it went wrong. */
      name: nameSchema.nullable(),
      /** Whether the map is being added to, or only used. */
      mode: z.enum(['mapping', 'using']),
    })
    .nullable(),
  /** What is being done with it now. */
  task: mapTaskSchema.nullable(),
  /** How the last task ended. */
  result: z.object({ ok: z.boolean(), text: z.string() }).nullable(),
});
export type MapStatus = z.infer<typeof mapStatusSchema>;

/** The position means nothing while the map is being replaced. */
export const isReplacingMap = ({ task }: MapStatus): boolean =>
  task !== null && task !== 'saving';

/**
 * Stops ROS after some minutes without driving. All times are in the server's clock, like `time`.
 */
export const idleTimeoutSchema = z.object({
  /** How long without driving, from idleTimeoutInMinutes. 0 means never. */
  minutes: z.number(),
  /** Until this time, or until somebody switches it back on. Null if it isn't paused. */
  pausedUntil: z.number().nullable(),
  /** When ROS will be stopped. Null while ROS isn't running, a job or trip goes on, or it is paused. */
  stopsAt: z.number().nullable(),
  /** When it last stopped ROS. */
  lastStop: z.number().nullable(),
});
export type IdleTimeoutState = z.infer<typeof idleTimeoutSchema>;

const waitSecondsSchema = z.int().min(0).max(3600);

/** A job as somebody starts it on the Tasks screen. */
export const jobSettingsSchema = z.discriminatedUnion('kind', [
  /** Go to the map's waypoints in random order, until it is ended. */
  z.strictObject({ kind: z.literal('wander'), waitSeconds: waitSecondsSchema }),
  /** Go to these waypoints in this order. */
  z.strictObject({
    kind: z.literal('patrol'),
    places: z.array(nameSchema).min(1).max(50),
    repeat: z.boolean(),
    waitSeconds: waitSecondsSchema,
  }),
]);
export type JobSettings = z.infer<typeof jobSettingsSchema>;

export const jobKindSchema = z.enum(['wander', 'patrol', 'goHome']);
export type JobKind = z.infer<typeof jobKindSchema>;

/** The job that goes on. Times are in the server's clock, like `time`. */
export const jobSchema = z.object({
  kind: jobKindSchema,
  status: z.enum(['going', 'waiting']),
  /** Where it is going, or waiting. */
  place: nameSchema,
  /** When it goes on to the next place. */
  waitUntil: z.number().nullable(),
  /** For a patrol: which of its places this is, from 0, and how many there are. */
  step: z.int(),
  steps: z.int().nullable(),
  /** How many times a patrol has begun again from its first place, from 1. */
  lap: z.int(),
});
export type Job = z.infer<typeof jobSchema>;

export const jobResultSchema = z.object({
  kind: jobKindSchema,
  ok: z.boolean(),
  text: z.string(),
  /** In the server's clock. */
  at: z.number(),
});
export type JobResult = z.infer<typeof jobResultSchema>;

/** Go to Home after some minutes without driving. Off whenever the server starts. */
export const goHomeSchema = z.object({
  on: z.boolean(),
  minutes: z.number(),
  /** When it will leave, if nothing happens before. In the server's clock. */
  startsAt: z.number().nullable(),
});
export type GoHome = z.infer<typeof goHomeSchema>;

/** In all of this, null means "unknown": the robot is not reporting it right now. */
export const robotStateSchema = z.object({
  /** When the server sent this, in ms by its own clock. Drive commands return it. */
  time: z.number(),
  simulated: z.boolean(),
  /** propeller_node is there. STOP and driving depend on this, and never on `ros`. */
  rosConnected: z.boolean(),
  /** The service that runs ROS. */
  ros: rosSchema,
  stop: z.object({
    /** Somebody asked for a stop and has not asked to resume. */
    requested: z.boolean(),
    /** What the robot itself says. */
    confirmed: z.boolean().nullable(),
  }),
  status: arloStatusSchema.nullable(),
  speed: speedSchema.nullable(),
  /** Where the robot is on the map. */
  position: poseSchema.nullable(),
  /** The lidar's node is running. False if it is missing well after propeller_node started. */
  lidar: z.boolean().nullable(),
  /** The trip that is going on, or how the last one ended. */
  navigation: navigationSchema.nullable(),
  map: mapStatusSchema,
  idle: idleTimeoutSchema,
  job: jobSchema.nullable(),
  /** How the last job ended. */
  lastJob: jobResultSchema.nullable(),
  goHome: goHomeSchema,
});
export type RobotState = z.infer<typeof robotStateSchema>;

export interface SpeedLevel extends Speed {
  name: string;
}
/** The fastest that the joystick can go at each setting, slowest first. */
export const speedLevels = [
  { name: 'Slow', linear: 0.15, angular: 0.5 },
  { name: 'Normal', linear: 0.3, angular: 0.8 },
  { name: 'Fast', linear: 0.5, angular: 1 },
] as const satisfies SpeedLevel[];
/** The server never goes faster than this, whatever it is asked for. */
export const MAX_SPEED: Speed = speedLevels[2];

/** Repeated while the joystick is held. Zero means that it was let go. */
export const driveCommandSchema = z.strictObject({
  type: z.literal('drive'),
  ...speedSchema.shape,
  /** The time of the newest state that the browser has. */
  stateTime: z.number(),
});
export type DriveCommand = z.infer<typeof driveCommandSchema>;

/** Go to a place on the map. */
export const navigateCommandSchema = z.strictObject({
  type: z.literal('navigate'),
  goal: poseSchema,
  /** The time of the newest state that the browser has. */
  stateTime: z.number(),
});
export type NavigateCommand = z.infer<typeof navigateCommandSchema>;

export const commandSchema = z.discriminatedUnion('type', [
  z.strictObject({ type: z.literal('stop') }),
  z.strictObject({ type: z.literal('resume') }),
  z.strictObject({ type: z.literal('startRos') }),
  z.strictObject({ type: z.literal('stopRos') }),
  /** Presses STOP, then turns the robot's computer off. */
  z.strictObject({ type: z.literal('shutDown') }),
  driveCommandSchema,
  navigateCommandSchema,
  z.strictObject({ type: z.literal('cancelNavigation') }),
  z.strictObject({
    type: z.literal('saveMap'),
    name: nameSchema,
    /** The user agreed to lose the map that has this name. */
    replace: z.boolean(),
  }),
  z.strictObject({ type: z.literal('loadMap'), name: nameSchema }),
  z.strictObject({ type: z.literal('setPosition'), position: poseSchema }),
  z.strictObject({ type: z.literal('continueMapping') }),
  z.strictObject({ type: z.literal('newMap') }),
  z.strictObject({ type: z.literal('deleteMap'), name: nameSchema }),
  z.strictObject({
    type: z.literal('saveWaypoint'),
    /** The map that the browser shows. */
    map: nameSchema,
    name: nameSchema,
    position: poseSchema,
    /** The user agreed to lose the waypoint that has this name. */
    replace: z.boolean(),
  }),
  z.strictObject({
    type: z.literal('deleteWaypoint'),
    map: nameSchema,
    name: nameSchema,
  }),
  z.strictObject({
    type: z.literal('startJob'),
    job: jobSettingsSchema,
    /** The time of the newest state that the browser has. */
    stateTime: z.number(),
  }),
  z.strictObject({ type: z.literal('cancelJob') }),
  z.strictObject({
    type: z.literal('setGoHome'),
    on: z.boolean(),
    minutes: z.int().min(1).max(120),
  }),
  /** Keep ROS running however long nobody drives, for 2 hours after the last command. */
  z.strictObject({ type: z.literal('pauseIdleTimeout'), paused: z.boolean() }),
  z.strictObject({
    type: z.literal('setLed'),
    led: z.int().min(0).max(31),
    on: z.boolean(),
  }),
]);
export type Command = z.infer<typeof commandSchema>;

export const commandReplySchema = z.discriminatedUnion('ok', [
  z.object({
    ok: z.literal(true),
    /** It worked, but there is something the user should know. */
    warning: z.string().optional(),
  }),
  z.object({ ok: z.literal(false), reason: z.string() }),
]);
export type CommandReply = z.infer<typeof commandReplySchema>;

/** Socket.io events. Payloads are unknown on arrival, so that they must be parsed. */
export interface ServerToClientEvents {
  state: (state: unknown) => void;
  /** The saved maps, on connecting and when they change. */
  maps: (maps: unknown) => void;
  /** Those of the current map, on connecting and when they change. Null if it isn't saved. */
  waypoints: (waypoints: unknown) => void;
  /** The rest is only sent to browsers that show the map. Null means unknown. */
  map: (map: unknown) => void;
  scan: (scan: unknown) => void;
  path: (path: unknown) => void;
  /** Only sent to browsers that show the sensors. */
  sensors: (report: unknown) => void;
}
export interface ClientToServerEvents {
  command: (command: unknown, reply: (reply: unknown) => void) => void;
  /** Whether this browser shows the map. */
  watchMap: (watching: unknown) => void;
  /** Whether this browser shows the sensors. */
  watchSensors: (watching: unknown) => void;
}

/** Controls for the simulated robot. Only served when the robot is simulated. */
export const simulatorControlsSchema = z.strictObject({
  /** Somebody is holding a joystick forward. */
  driving: z.boolean(),
  /** Nav2 is driving to a goal that was not set on the page. */
  navigating: z.boolean(),
  /** ROS is running. */
  ros: z.boolean(),
  /** Starting ROS takes a long time. */
  slowStart: z.boolean(),
  /** Starting ROS fails. */
  failStart: z.boolean(),
  /** propeller_node has hung: no reports, and no answer to a stop. */
  silent: z.boolean(),
  /** The robot answers a stop, but does not stop. */
  ignoreStop: z.boolean(),
  /** Nav2 does not answer. */
  navigationSilent: z.boolean(),
  /** Nav2 finds no way to any goal. */
  noPath: z.boolean(),
  batteryLow: z.boolean(),
  /** The sensors see something in front of the robot. */
  obstacle: z.boolean(),
  /** The lidar sends nothing, so the robot no longer knows where it is. */
  lidarSilent: z.boolean(),
  /** slam_toolbox says that it saved the map, but writes nothing. */
  failSave: z.boolean(),
  /** slam_toolbox says that it loaded a map, but keeps the old one. */
  failLoad: z.boolean(),
  /** A PING sensor always reads the same, as an unconnected one does. */
  stuckSensor: z.boolean(),
  /** An IR sensor jumps around. */
  noisySensor: z.boolean(),
  /** Somebody holds the first button down. */
  buttonHeld: z.boolean(),
  /** The gyro heading drifts away while the robot stands still. */
  gyroDrift: z.boolean(),
});
export type SimulatorControls = z.infer<typeof simulatorControlsSchema>;
