import { z } from 'zod';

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

/** In all of this, null means "unknown": the robot is not reporting it right now. */
export const robotStateSchema = z.object({
  /** When the server sent this, in ms by its own clock. Drive commands return it. */
  time: z.number(),
  simulated: z.boolean(),
  rosConnected: z.boolean(),
  stop: z.object({
    /** Somebody asked for a stop and has not asked to resume. */
    requested: z.boolean(),
    /** What the robot itself says. */
    confirmed: z.boolean().nullable(),
  }),
  status: arloStatusSchema.nullable(),
  speed: speedSchema.nullable(),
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

export const commandSchema = z.discriminatedUnion('type', [
  z.strictObject({ type: z.literal('stop') }),
  z.strictObject({ type: z.literal('resume') }),
  driveCommandSchema,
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
}
export interface ClientToServerEvents {
  command: (command: unknown, reply: (reply: unknown) => void) => void;
}

/** Controls for the simulated robot. Only served when the robot is simulated. */
export const simulatorControlsSchema = z.strictObject({
  /** Somebody is holding a joystick forward. */
  driving: z.boolean(),
  /** Nav2 is driving to a goal. */
  navigating: z.boolean(),
  /** ROS is running. */
  ros: z.boolean(),
  /** propeller_node has hung: no reports, and no answer to a stop. */
  silent: z.boolean(),
  /** The robot answers a stop, but does not stop. */
  ignoreStop: z.boolean(),
  /** Nav2 does not answer. */
  navigationSilent: z.boolean(),
  batteryLow: z.boolean(),
  /** The sensors see something in front of the robot. */
  obstacle: z.boolean(),
});
export type SimulatorControls = z.infer<typeof simulatorControlsSchema>;
