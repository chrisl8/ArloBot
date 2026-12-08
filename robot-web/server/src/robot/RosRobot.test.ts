import { afterEach, beforeEach, expect, it, vi } from 'vitest';
import { RosRobot } from './RosRobot.ts';

const STOP_TOPIC = '/emergency_stop_active';

function fakeClient() {
  return {
    isServiceServerAvailable: vi.fn(() => true),
    sendRequestAsync: vi.fn((): Promise<unknown> =>
      Promise.resolve({ success: true, message: '' }),
    ),
  };
}

let listeners: Map<string, (message: unknown) => void>;
let stopClient: ReturnType<typeof fakeClient>;
let cancelClient: ReturnType<typeof fakeClient>;
let publish: ReturnType<typeof vi.fn<(message: object) => void>>;
let publishers: number;
let robot: RosRobot;

beforeEach(() => {
  vi.useFakeTimers();
  listeners = new Map();
  stopClient = fakeClient();
  cancelClient = fakeClient();
  publish = vi.fn<(message: object) => void>();
  publishers = 0;
  robot = new RosRobot({
    node: {
      createSubscription: (_type, topic, _options, callback) =>
        listeners.set(topic, callback),
      createPublisher: () => ({ publish }),
      createClient: (_type, service) =>
        service === '/emergency_stop' ? stopClient : cancelClient,
      countPublishers: (topic) => (topic === STOP_TOPIC ? publishers : 0),
      spin: () => {},
    },
    latestOnly: {},
    shutdown: () => {},
  });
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

it('cancels every goal, and has nothing to cancel without Nav2', async () => {
  await robot.cancelNavigation();
  expect(cancelClient.sendRequestAsync).toHaveBeenCalledWith(
    {
      goal_info: {
        goal_id: { uuid: new Uint8Array(16) },
        stamp: { sec: 0, nanosec: 0 },
      },
    },
    { timeout: 2000 },
  );
  cancelClient.isServiceServerAvailable.mockReturnValue(false);
  await robot.cancelNavigation();
  expect(cancelClient.sendRequestAsync).toHaveBeenCalledTimes(1);
});

it('publishes drive commands', () => {
  robot.drive(0.2, -0.5);
  expect(publish).toHaveBeenCalledWith({
    linear: { x: 0.2, y: 0, z: 0 },
    angular: { x: 0, y: 0, z: -0.5 },
  });
});
