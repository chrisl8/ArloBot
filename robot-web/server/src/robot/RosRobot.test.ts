import { afterEach, beforeEach, expect, it, vi } from 'vitest';
import { RosRobot, type RosGoalHandle } from './RosRobot.ts';
import { rawTransformsSchema } from './rosMessages.ts';

const STOP_TOPIC = '/emergency_stop_active';
const GOAL_STATUS_TOPIC = '/navigate_to_pose/_action/status';
const SLAM = '/slam_toolbox/';

function fakeClient() {
  return {
    isServiceServerAvailable: vi.fn(() => true),
    sendRequestAsync: vi.fn((): Promise<unknown> =>
      Promise.resolve({ success: true, message: '' }),
    ),
  };
}

let listeners: Map<string, (message: unknown) => void>;
let clients: Map<string, ReturnType<typeof fakeClient>>;
let stopClient: ReturnType<typeof fakeClient>;
let cancelClient: ReturnType<typeof fakeClient>;
let controllerCancelClient: ReturnType<typeof fakeClient>;
let calls: [service: string, request: unknown][];
let sendGoal: ReturnType<
  typeof vi.fn<
    (
      goal: object,
      onFeedback: (feedback: unknown) => void,
    ) => Promise<RosGoalHandle>
  >
>;
let navigatorAvailable: boolean;
let navigatorPublishers: number;
let scanPublishers: number;
let publish: ReturnType<typeof vi.fn<(message: object) => void>>;
let publishers: number;
let robot: RosRobot;

function client(service: string) {
  const found = clients.get(service);
  if (!found) {
    throw new Error(`There is no client for ${service}`);
  }
  return found;
}

const send = (topic: string, message: unknown) =>
  listeners.get(topic)?.(
    topic === '/tf'
      ? toBytes(message as ReturnType<typeof transform>)
      : message,
  );

/** As ROS sends it. The real bytes below check that this is right. */
function toBytes({ transforms }: ReturnType<typeof transform>): Uint8Array {
  const bytes = Buffer.alloc(1000);
  let offset = 4;
  bytes[1] = 1;
  const align = (size: number) => {
    offset = 4 + Math.ceil((offset - 4) / size) * size;
  };
  const uint = (value: number) => {
    align(4);
    offset = bytes.writeUInt32LE(value, offset);
  };
  const string = (value: string) => {
    uint(value.length + 1);
    offset += bytes.write(value, offset) + 1;
  };
  uint(transforms.length);
  for (const { header, child_frame_id, transform } of transforms) {
    uint(header.stamp.sec);
    uint(header.stamp.nanosec);
    string(header.frame_id);
    string(child_frame_id);
    align(8);
    const { translation: t, rotation: r } = transform;
    for (const value of [t.x, t.y, t.z, r.x, r.y, r.z, r.w]) {
      offset = bytes.writeDoubleLE(value, offset);
    }
  }
  return bytes.subarray(0, offset);
}

const transform = (
  parent: string,
  child: string,
  ms: number,
  [x, y, heading]: [number, number, number],
) => ({
  transforms: [
    {
      header: {
        stamp: { sec: Math.floor(ms / 1000), nanosec: (ms % 1000) * 1e6 },
        frame_id: parent,
      },
      child_frame_id: child,
      transform: {
        translation: { x, y, z: 0 },
        rotation: {
          x: 0,
          y: 0,
          z: Math.sin(heading / 2),
          w: Math.cos(heading / 2),
        },
      },
    },
  ],
});

/** slam_toolbox is only believed when its time changes. */
function locate(at: [number, number, number]) {
  send('/tf', transform('map', 'odom', 9900, at));
  send('/tf', transform('map', 'odom', 10_000, at));
}

/** A goal that Nav2 has answered, and that ends when told to. */
function fakeGoal(accepted = true) {
  let status = '';
  const { promise, resolve } = Promise.withResolvers<unknown>();
  const handle = {
    isAccepted: () => accepted,
    isSucceeded: () => status === 'succeeded',
    isCanceled: () => status === 'canceled',
    getResult: () => promise,
    cancelGoal: vi.fn(() => Promise.resolve({})),
  };
  const end = (newStatus: string, result: object = {}) => {
    status = newStatus;
    resolve(result);
  };
  return { handle, end };
}

const progress = () => ({ accepted: vi.fn(), distance: vi.fn() });
const goal = { x: 1, y: 2, heading: Math.PI / 2 };

beforeEach(() => {
  vi.useFakeTimers();
  listeners = new Map();
  clients = new Map();
  calls = [];
  sendGoal = vi.fn();
  navigatorAvailable = true;
  navigatorPublishers = 1;
  scanPublishers = 1;
  publish = vi.fn<(message: object) => void>();
  publishers = 0;
  robot = new RosRobot({
    node: {
      createSubscription: (_type, topic, _options, callback) => {
        listeners.set(topic, callback);
        return topic;
      },
      destroySubscription: (topic) => listeners.delete(topic as string),
      createPublisher: () => ({ publish }),
      createClient: (_type, service) => {
        const client = fakeClient();
        clients.set(service, client);
        return {
          isServiceServerAvailable: client.isServiceServerAvailable,
          sendRequestAsync: (...args) => {
            calls.push([service, args[0]]);
            return (
              client.sendRequestAsync as (...a: unknown[]) => Promise<unknown>
            )(...args);
          },
        };
      },
      countPublishers: (topic) =>
        topic === STOP_TOPIC
          ? publishers
          : topic === '/scan'
            ? scanPublishers
            : navigatorPublishers,
      spin: () => {},
    },
    createActionClient: () => ({
      isActionServerAvailable: () => navigatorAvailable,
      sendGoal,
    }),
    qos: {
      latestOnly: {},
      keptByPublisher: {},
      rawTransforms: {},
      staticTransforms: {},
      sensor: {},
    },
    shutdown: () => {},
  });
  stopClient = client('/emergency_stop');
  cancelClient = client('/navigate_to_pose/_action/cancel_goal');
  controllerCancelClient = client('/follow_path/_action/cancel_goal');
  robot.start();
});

afterEach(() => {
  robot.close();
  vi.restoreAllMocks();
  vi.useRealTimers();
});

it('is connected while propeller_node exists, even if it sends nothing', () => {
  const connection = vi.fn();
  robot.on('connection', connection);
  publishers = 1;
  vi.advanceTimersByTime(60_000);
  expect(connection.mock.calls).toEqual([[true]]);
  publishers = 0;
  vi.advanceTimersByTime(500);
  expect(connection.mock.calls).toEqual([[true], [false]]);
});

it('passes on what the robot reports, and ignores nonsense', () => {
  vi.spyOn(console, 'error').mockImplementation(() => {});
  const stopActive = vi.fn();
  const speed = vi.fn();
  robot.on('stopActive', stopActive);
  robot.on('speed', speed);
  listeners.get(STOP_TOPIC)?.({ data: true });
  listeners.get(STOP_TOPIC)?.({ data: 'yes' });
  listeners.get('/odom')?.({
    twist: { twist: { linear: { x: 0.2, y: 0 }, angular: { z: -0.1 } } },
  });
  expect(stopActive.mock.calls).toEqual([[true]]);
  expect(speed.mock.calls).toEqual([[{ linear: 0.2, angular: -0.1 }]]);
});

it('sends stops with a time limit, and rejects unless the robot accepts', async () => {
  await robot.setEmergencyStop(true);
  expect(stopClient.sendRequestAsync).toHaveBeenCalledWith(
    { data: true },
    { timeout: 2000 },
  );
  stopClient.sendRequestAsync.mockResolvedValue({
    success: false,
    message: 'no board',
  });
  await expect(robot.setEmergencyStop(true)).rejects.toThrow('no board');
  stopClient.sendRequestAsync.mockRejectedValue(new Error('timed out'));
  await expect(robot.setEmergencyStop(true)).rejects.toThrow('timed out');
  stopClient.isServiceServerAvailable.mockReturnValue(false);
  await expect(robot.setEmergencyStop(true)).rejects.toThrow('not running');
});

const everyGoal = {
  goal_info: {
    goal_id: { uuid: new Uint8Array(16) },
    stamp: { sec: 0, nanosec: 0 },
  },
};

it("cancels every goal, also the controller's, and has nothing to cancel without Nav2", async () => {
  await robot.cancelNavigation();
  for (const cancel of [cancelClient, controllerCancelClient]) {
    expect(cancel.sendRequestAsync).toHaveBeenCalledWith(everyGoal, {
      timeout: 2000,
    });
    cancel.isServiceServerAvailable.mockReturnValue(false);
  }
  await robot.cancelNavigation();
  expect(cancelClient.sendRequestAsync).toHaveBeenCalledTimes(1);
  expect(controllerCancelClient.sendRequestAsync).toHaveBeenCalledTimes(1);
});

it('publishes drive commands', () => {
  robot.drive(0.2, -0.5);
  expect(publish).toHaveBeenCalledWith({
    linear: { x: 0.2, y: 0, z: 0 },
    angular: { x: 0, y: 0, z: -0.5 },
  });
});

it('combines the odometry with the correction of slam_toolbox', () => {
  const position = vi.fn();
  robot.on('position', position);
  send('/tf', transform('odom', 'base_footprint', 10_000, [1, 0, 0]));
  expect(position).not.toHaveBeenCalled(); // There is no map yet.
  locate([5, 5, Math.PI / 2]);
  send('/tf', transform('odom', 'base_footprint', 10_050, [2, 0, 0]));
  const [[found]] = position.mock.calls as [[typeof goal]];
  expect(found.x).toBeCloseTo(5);
  expect(found.y).toBeCloseTo(7);
  expect(found.heading).toBeCloseTo(Math.PI / 2);
});

it('has no position if slam_toolbox only repeats itself', () => {
  locate([0, 0, 0]);
  const position = vi.fn();
  robot.on('position', position);
  for (let i = 0; i < 40; i += 1) {
    vi.advanceTimersByTime(50);
    send('/tf', transform('map', 'odom', 10_000, [0, 0, 0]));
    send(
      '/tf',
      transform('odom', 'base_footprint', 10_050 + i * 50, [0, 0, 0]),
    );
  }
  expect(position.mock.calls.length).toBeGreaterThan(15);
  expect(position.mock.calls.length).toBeLessThan(21);
});

it('only listens to the map, lidar and path while somebody watches', () => {
  const topics = ['/map', '/scan', '/plan'];
  expect(topics.filter((topic) => listeners.has(topic))).toEqual([]);
  robot.watchMap(true);
  expect(topics.filter((topic) => listeners.has(topic))).toEqual(topics);
  robot.watchMap(false);
  expect(topics.filter((topic) => listeners.has(topic))).toEqual([]);
});

it('converts the map, with unknown cells', () => {
  const map = vi.fn();
  robot.on('map', map);
  robot.watchMap(true);
  send('/map', {
    info: {
      resolution: 0.05,
      width: 3,
      height: 1,
      origin: { position: { x: -1, y: -2, z: 0 } },
    },
    data: Int8Array.from([-1, 0, 100]),
  });
  expect(map).toHaveBeenCalledWith({
    width: 3,
    height: 1,
    resolution: 0.05,
    x: -1,
    y: -2,
    cells: Uint8Array.from([255, 0, 100]),
  });
});

it('places lidar points where the robot was then, with the lidar turned around', () => {
  const scan = vi.fn();
  robot.on('scan', scan);
  robot.watchMap(true);
  send('/tf_static', transform('base_footprint', 'base_link', 0, [0, 0, 0]));
  send('/tf_static', transform('base_link', 'rplidar', 0, [0.1, 0, Math.PI]));
  // The robot turns over the end of the range of angles.
  send('/tf', transform('odom', 'base_footprint', 10_000, [0, 0, 3.1]));
  send(
    '/tf',
    transform('odom', 'base_footprint', 10_100, [
      1,
      0,
      3.1 + 0.2 - 2 * Math.PI,
    ]),
  );
  locate([0, 0, 0]);
  send('/scan', {
    header: { stamp: { sec: 10, nanosec: 50e6 }, frame_id: 'rplidar' },
    angle_min: 0,
    angle_increment: Math.PI / 2,
    range_min: 0.15,
    range_max: 25,
    ranges: Float32Array.from([2, Infinity, NaN, 0]),
  });
  const [[{ position, points }]] = scan.mock.calls as [
    [{ position: typeof goal; points: number[] }],
  ];
  expect(position.x).toBeCloseTo(0.5);
  expect(Math.cos(position.heading - 3.2)).toBeCloseTo(1);
  expect(points).toHaveLength(2);
  expect(points[0]).toBeCloseTo(-1.9);
  expect(points[1]).toBeCloseTo(0);
});

it('still knows where the lidar is after only propeller_node restarted', () => {
  const scan = vi.fn();
  robot.on('scan', scan);
  robot.watchMap(true);
  send('/tf_static', transform('base_footprint', 'rplidar', 0, [0, 0, 0]));
  publishers = 1;
  vi.advanceTimersByTime(500);
  publishers = 0;
  vi.advanceTimersByTime(500);
  send('/tf', transform('odom', 'base_footprint', 10_000, [0, 0, 0]));
  locate([0, 0, 0]);
  send('/scan', {
    header: { stamp: { sec: 10, nanosec: 0 }, frame_id: 'rplidar' },
    angle_min: 0,
    angle_increment: 1,
    range_min: 0.15,
    range_max: 25,
    ranges: Float32Array.from([2]),
  });
  expect(scan).toHaveBeenCalledTimes(1);
});

it('follows a goal until it arrives', async () => {
  const { handle, end } = fakeGoal();
  sendGoal.mockResolvedValue(handle);
  const { accepted, distance } = progress();
  const trip = robot.navigate(goal, { accepted, distance });
  await vi.advanceTimersByTimeAsync(0);
  expect(accepted).toHaveBeenCalledTimes(1);
  const [sent, onFeedback] = sendGoal.mock.calls[0] ?? [];
  expect(sent).toMatchObject({
    pose: {
      header: { frame_id: 'map' },
      pose: {
        position: { x: 1, y: 2 },
        orientation: { z: Math.sin(Math.PI / 4), w: Math.cos(Math.PI / 4) },
      },
    },
  });
  onFeedback?.({ distance_remaining: 1.5 });
  expect(distance).toHaveBeenCalledWith(1.5);
  // A trip has no time limit.
  await vi.advanceTimersByTimeAsync(600_000);
  end('succeeded');
  expect(await trip).toEqual({ status: 'arrived' });
});

it('says why a goal failed, or that it was cancelled', async () => {
  const failed = fakeGoal();
  sendGoal.mockResolvedValue(failed.handle);
  failed.end('aborted', { error_code: 208, error_msg: '' });
  expect(await robot.navigate(goal, progress())).toEqual({
    status: 'failed',
    reason: 'there is no way to get there',
  });
  const cancelled = fakeGoal();
  sendGoal.mockResolvedValue(cancelled.handle);
  cancelled.end('canceled');
  expect(await robot.navigate(goal, progress())).toEqual({
    status: 'cancelled',
  });
});

it('stops the controller when a trip fails, as it can drive on', async () => {
  const arrived = fakeGoal();
  sendGoal.mockResolvedValue(arrived.handle);
  arrived.end('succeeded');
  await robot.navigate(goal, progress());
  expect(controllerCancelClient.sendRequestAsync).not.toHaveBeenCalled();

  const failed = fakeGoal();
  sendGoal.mockResolvedValue(failed.handle);
  failed.end('aborted', { error_code: 102, error_msg: '' });
  await robot.navigate(goal, progress());
  expect(controllerCancelClient.sendRequestAsync).toHaveBeenCalledWith(
    everyGoal,
    { timeout: 2000 },
  );

  // Still a failure, with its reason, if that is not answered.
  vi.spyOn(console, 'error').mockImplementation(() => {});
  controllerCancelClient.sendRequestAsync.mockRejectedValue(
    new Error('timeout'),
  );
  const again = fakeGoal();
  sendGoal.mockResolvedValue(again.handle);
  again.end('aborted', { error_code: 102, error_msg: '' });
  expect(await robot.navigate(goal, progress())).toMatchObject({
    status: 'failed',
    reason: 'Nav2 lost the position of the robot',
  });
});

it('says that the lidar is missing, after giving it time to start', () => {
  const lidar = vi.fn();
  robot.on('lidar', lidar);
  scanPublishers = 0;
  publishers = 1;
  vi.advanceTimersByTime(19_000);
  expect(lidar).not.toHaveBeenCalled();
  vi.advanceTimersByTime(1500);
  expect(lidar.mock.calls).toEqual([[false]]);
  scanPublishers = 1;
  vi.advanceTimersByTime(500);
  expect(lidar.mock.calls).toEqual([[false], [true]]);
  // Once it was there, it is missing at once.
  scanPublishers = 0;
  vi.advanceTimersByTime(500);
  expect(lidar.mock.calls).toEqual([[false], [true], [false]]);
  // Nothing while propeller_node is gone, and the wait starts again after.
  publishers = 0;
  vi.advanceTimersByTime(60_000);
  publishers = 1;
  vi.advanceTimersByTime(19_000);
  expect(lidar).toHaveBeenCalledTimes(3);
  vi.advanceTimersByTime(1500);
  expect(lidar).toHaveBeenCalledTimes(4);
});

it('rejects if Nav2 is missing or refuses the goal', async () => {
  sendGoal.mockResolvedValue(fakeGoal(false).handle);
  await expect(robot.navigate(goal, progress())).rejects.toThrow('refused');
  navigatorAvailable = false;
  await expect(robot.navigate(goal, progress())).rejects.toThrow('not running');
  expect(sendGoal).toHaveBeenCalledTimes(1);
});

it('cancels a goal that is accepted after we gave up', async () => {
  const { promise, resolve } = Promise.withResolvers<RosGoalHandle>();
  sendGoal.mockReturnValue(promise);
  const { accepted, distance } = progress();
  const trip = expect(
    robot.navigate(goal, { accepted, distance }),
  ).rejects.toThrow('did not answer');
  await vi.advanceTimersByTimeAsync(5000);
  await trip;
  const { handle } = fakeGoal();
  resolve(handle);
  await vi.advanceTimersByTimeAsync(0);
  expect(handle.cancelGoal).toHaveBeenCalledTimes(1);
  expect(accepted).not.toHaveBeenCalled();
});

it('ends a trip if Nav2 disappears', async () => {
  sendGoal.mockResolvedValue(fakeGoal().handle);
  const trip = expect(robot.navigate(goal, progress())).rejects.toThrow(
    'Nav2 has stopped',
  );
  await vi.advanceTimersByTimeAsync(1000);
  navigatorPublishers = 0;
  await vi.advanceTimersByTimeAsync(500);
  await trip;
});

it('reports goals of others, again after a reconnect, and none without Nav2', () => {
  const navigating = vi.fn();
  robot.on('navigating', navigating);
  publishers = 1;
  vi.advanceTimersByTime(500);
  send(GOAL_STATUS_TOPIC, { status_list: [{ status: 4 }, { status: 2 }] });
  expect(navigating.mock.calls).toEqual([[true]]);
  publishers = 0;
  vi.advanceTimersByTime(500);
  publishers = 1;
  vi.advanceTimersByTime(500);
  expect(navigating.mock.calls).toEqual([[true], [true]]);
  navigatorPublishers = 0;
  vi.advanceTimersByTime(500);
  expect(navigating.mock.calls).toEqual([[true], [true], [false]]);
});

it('keeps a note of the map in slam_toolbox', async () => {
  const map = { name: 'house', mode: 'using' as const, start: goal };
  const set = client(`${SLAM}set_parameters`);
  set.sendRequestAsync.mockResolvedValue({
    results: [{ successful: true, reason: '' }],
  });
  await robot.setLoadedMap(map);
  const [[service, request]] = calls as [
    [
      string,
      { parameters: [{ name: string; value: { string_value: string } }] },
    ],
  ];
  expect(service).toBe(`${SLAM}set_parameters`);
  const [{ name, value }] = request.parameters;
  expect(name).toBe('map_file_name');
  const get = client(`${SLAM}get_parameters`);
  get.sendRequestAsync.mockResolvedValue({ values: [value] });
  expect(await robot.getLoadedMap()).toEqual(map);
  // As it is when slam_toolbox has just started.
  get.sendRequestAsync.mockResolvedValue({ values: [{ string_value: '' }] });
  expect(await robot.getLoadedMap()).toMatchObject({
    name: null,
    mode: 'mapping',
  });
  set.sendRequestAsync.mockResolvedValue({
    results: [{ successful: false, reason: 'read only' }],
  });
  await expect(robot.setLoadedMap(map)).rejects.toThrow('read only');
});

it('loads a map to use it or to add to it, and clears the costmaps', async () => {
  await robot.loadMap('/maps/house', 'using', goal);
  expect(calls).toEqual([
    [`${SLAM}set_localization_mode`, { data: true }],
    [
      `${SLAM}deserialize_map`,
      {
        filename: '/maps/house',
        match_type: 3,
        initial_pose: { x: 1, y: 2, theta: goal.heading },
      },
    ],
    ['/global_costmap/clear_entirely_global_costmap', { request: {} }],
    ['/local_costmap/clear_entirely_local_costmap', { request: {} }],
  ]);
  calls = [];
  await robot.loadMap('/maps/house', 'mapping', goal);
  expect(calls.slice(0, 2)).toMatchObject([
    [`${SLAM}set_localization_mode`, { data: false }],
    [`${SLAM}deserialize_map`, { match_type: 2 }],
  ]);
});

it('starts a new map in mapping mode, and forgets the position on the old one', async () => {
  locate([0, 0, 0]);
  const position = vi.fn();
  robot.on('position', position);
  await robot.newMap();
  expect(calls.slice(0, 2)).toEqual([
    [`${SLAM}set_localization_mode`, { data: false }],
    [`${SLAM}reset`, { pause_new_measurements: false }],
  ]);
  send('/tf', transform('map', 'odom', 10_000, [0, 0, 0]));
  send('/tf', transform('odom', 'base_footprint', 10_050, [0, 0, 0]));
  expect(position).not.toHaveBeenCalled();
});

it('rejects if a map cannot be saved or slam_toolbox is missing', async () => {
  const save = client(`${SLAM}serialize_map`);
  save.sendRequestAsync.mockResolvedValue({ result: 0 });
  await robot.saveMap('/maps/house');
  save.sendRequestAsync.mockResolvedValue({ result: 255 });
  await expect(robot.saveMap('/maps/house')).rejects.toThrow('write');
  save.isServiceServerAvailable.mockReturnValue(false);
  await expect(robot.saveMap('/maps/house')).rejects.toThrow('not running');
});

it('reads the bytes of /tf', () => {
  // Made by rclpy: odom to base_footprint and map to odom, with noise between the values.
  const bytes = Buffer.from(
    'AAEAAAIAAADcuxhrgLLmDgUAAABvZG9tAAAAAA8AAABiYXNlX2Zvb3RwcmludAAABAAAAAAAAAAAAPg/AAAAAAAAAsAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAzMzMzMzPjP5qZmZmZmek/3LsYawBlzR0EAAAAbWFwAAUAAABvZG9tAAAAAPjwYuEAAAAAAAAIQAAAAAAAAALAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAMzMzMzMz4z+amZmZmZnpPw==',
    'base64',
  );
  const pose = { y: -2.25, heading: expect.closeTo(1.287, 3) as number };
  expect(rawTransformsSchema.parse(bytes)).toEqual([
    {
      parent: 'odom',
      child: 'base_footprint',
      time: 1796783068250,
      pose: { x: 1.5, ...pose },
    },
    {
      parent: 'map',
      child: 'odom',
      time: 1796783068500,
      pose: { x: 3, ...pose },
    },
  ]);
  expect(rawTransformsSchema.safeParse(bytes.subarray(0, 90)).success).toBe(
    false,
  );
});
