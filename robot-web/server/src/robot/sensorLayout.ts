import { sensorLayoutSchema, type SensorLayout } from '@robot-web/shared';

// What each reading from the Propeller board means on twoflower.
//
// The firmware is built with these numbers from
// ~/.arlobot/per_robot_settings_for_propeller_c_code.h, and ROS can't ask the
// board for them. If that file changes and the board is flashed again, change
// this too. The safety rules are in safetyOverrideCog.h.

/** MAX_DISTANCE */
const MAX = 70;
/** IR_MAX_DISTANCE */
const IR_MAX = 50;
/** FLOOR_DISTANCE: a cliff sensor that reads more than this sees a cliff. */
const FLOOR = 40;

/** haltDistance and startSlowDownDistance, by PING sensor. */
const halt = [5, 10, 12, 10, 5, 5, 10, 12, 10, 5];
const slowDown = [8, 40, MAX, 40, 8, 8, 40, MAX, 40, 8];

/** propeller_node's angles, 28 degrees apart. */
const names: [string, number][] = [
  ['Front far left', 56],
  ['Front near left', 28],
  ['Front center', 0],
  ['Front near right', -28],
  ['Front far right', -56],
  ['Rear far right', -124],
  ['Rear near right', -152],
  ['Rear center', 180],
  ['Rear near left', 152],
  ['Rear far left', 124],
];

const ping = names.map(([name, angle], index) => ({
  name,
  angle,
  halt: halt[index] ?? null,
  slowDown: slowDown[index] ?? null,
  cliff: null,
}));

/** IRstartSlowDownDistance. The front IR sensors use the PING sensors' halt distances. */
const irSlowDown = [8, 20, IR_MAX, 20, 8];
const cliffSensor = (name: string) => ({
  name,
  angle: null,
  halt: null,
  slowDown: null,
  cliff: FLOOR,
});

export const sensorLayout: SensorLayout = sensorLayoutSchema.parse({
  ping,
  ir: [
    ...ping.slice(0, 5).map((sensor, index) => ({
      ...sensor,
      slowDown: irSlowDown[index],
    })),
    // FIRST_CLIFF_SENSOR 5, NUMBER_OF_CLIFF_SENSORS 2
    cliffSensor('Cliff 1'),
    cliffSensor('Cliff 2'),
    // FIRST_REAR_IR_SENSOR_NUMBER 7. Its IRstartSlowDownDistance is 0,
    // and the board only looks at a reading below that, so it never acts on it.
    {
      name: 'Rear center',
      angle: 180,
      halt: null,
      slowDown: null,
      cliff: null,
    },
  ],
  floor: ['Floor 1', 'Floor 2', 'Floor 3', 'Floor 4'],
  buttons: ['Button 1', 'Button 2', 'Button 3', 'Button 4'],
  // ROSInterfaceForArloBot.c sets them all in its main loop, so ToggleLED can't change them.
  leds: [
    { name: 'White: the board is running', setByBoard: true },
    { name: 'Yellow: escaping', setByBoard: true },
    { name: 'Left green: safe to go forward', setByBoard: true },
    { name: 'Blue: the sensors slow the robot down', setByBoard: true },
    { name: 'Right green: safe to reverse', setByBoard: true },
  ],
});
