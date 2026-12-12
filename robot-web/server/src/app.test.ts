import { mkdtempSync, rmSync, writeFileSync } from 'node:fs';
import { homedir, tmpdir } from 'node:os';
import { join } from 'node:path';
import {
  robotStateSchema,
  type ClientToServerEvents,
  type RobotState,
  type ServerToClientEvents,
} from '@robot-web/shared';
import { io, type Socket } from 'socket.io-client';
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { startApp } from './app.ts';
import { readConfig } from './config.ts';
import { readIdleMinutes } from './settings.ts';

describe('server', () => {
  let stateFolder: string;
  let app: Awaited<ReturnType<typeof startApp>>;
  let socket: Socket<ServerToClientEvents, ClientToServerEvents>;
  let state: RobotState | undefined;

  beforeEach(async () => {
    stateFolder = mkdtempSync(join(tmpdir(), 'robot-web-test-'));
    app = await startApp({
      robot: 'simulated',
      host: '127.0.0.1',
      port: 0,
      stateFolder,
      mapFolder: join(stateFolder, 'maps'),
      waypointFolder: join(stateFolder, 'waypoints'),
      idleMinutes: 15,
    });
    socket = io(`http://127.0.0.1:${app.port}`);
    state = undefined;
    socket.on('state', (raw) => {
      state = robotStateSchema.parse(raw);
    });
    await vi.waitFor(() => expect(state?.status).toBeTruthy());
  });

  afterEach(async () => {
    socket.close();
    await app.close();
    rmSync(stateFolder, { recursive: true, force: true });
  });

  const send = (command: unknown) =>
    socket.timeout(2000).emitWithAck('command', command);

  it('runs commands, replies and sends the new state', async () => {
    expect(await send({ type: 'stop' })).toEqual({ ok: true });
    await vi.waitFor(() =>
      expect(state?.stop).toEqual({ requested: true, confirmed: true }),
    );
    expect(await send({ type: 'resume' })).toEqual({ ok: true });
    await vi.waitFor(() =>
      expect(state?.stop).toEqual({ requested: false, confirmed: false }),
    );
  });

  it('refuses unknown commands', async () => {
    expect(await send({ type: 'explode' })).toMatchObject({ ok: false });
    expect(await send(null)).toMatchObject({ ok: false });
  });

  it('refuses connections from other web sites', async () => {
    const poll = (origin: string) =>
      fetch(`http://127.0.0.1:${app.port}/socket.io/?EIO=4&transport=polling`, {
        headers: { origin },
      });
    expect((await poll('http://evil.example')).status).toBe(403);
    expect((await poll(`http://127.0.0.1:${app.port}`)).status).toBe(200);
  });

  it('checks simulator controls', async () => {
    const post = (body: unknown) =>
      fetch(`http://127.0.0.1:${app.port}/simulator`, {
        method: 'POST',
        headers: { 'content-type': 'application/json' },
        body: JSON.stringify(body),
      });
    expect((await post({ fly: true })).status).toBe(400);
    const response = await post({ driving: true });
    expect(response.status).toBe(200);
    expect(await response.json()).toMatchObject({ driving: true });
  });
});

describe('readConfig', () => {
  it('refuses to point the simulator at the real robot', () => {
    for (const folder of ['.arlobot', '.arlobot/status']) {
      expect(() =>
        readConfig({ ROBOT_WEB_STATE_FOLDER: join(homedir(), folder) }),
      ).toThrow('must not use');
    }
  });

  it('listens only on this machine by default', () => {
    expect(readConfig({})).toMatchObject({ host: '127.0.0.1', port: 8081 });
  });

  it('uses the simulated robot unless told otherwise', () => {
    expect(readConfig({}).robot).toBe('simulated');
    expect(() => readConfig({ ROBOT_WEB_ROBOT: 'real' })).toThrow('must be');
  });

  it('shares the stop file of propeller_node with the real robot', () => {
    expect(readConfig({ ROBOT_WEB_ROBOT: 'ros' }).stateFolder).toBe(
      join(homedir(), '.arlobot/status'),
    );
    expect(() =>
      readConfig({ ROBOT_WEB_ROBOT: 'ros', ROBOT_WEB_STATE_FOLDER: '/tmp' }),
    ).toThrow('only for the simulated robot');
  });
});

describe('readIdleMinutes', () => {
  let folder: string;
  const write = (name: string, contents: string) => {
    const file = join(folder, name);
    writeFileSync(file, contents);
    return file;
  };

  beforeEach(() => {
    folder = mkdtempSync(join(tmpdir(), 'robot-web-test-'));
    vi.spyOn(console, 'error').mockImplementation(() => {});
  });
  afterEach(() => {
    rmSync(folder, { recursive: true, force: true });
    vi.restoreAllMocks();
  });

  it('takes the template value, unless the robot has its own', () => {
    expect(readIdleMinutes(null)).toBe(15);
    expect(readIdleMinutes(join(folder, 'missing.json'))).toBe(15);
    expect(
      readIdleMinutes(write('own.json', '{"idleTimeoutInMinutes": 0}')),
    ).toBe(0);
    expect(readIdleMinutes(write('other.json', '{"robotName": "x"}'))).toBe(15);
  });

  it('falls back to the template if the file is broken', () => {
    expect(readIdleMinutes(write('bad.json', '{'))).toBe(15);
    expect(
      readIdleMinutes(write('neg.json', '{"idleTimeoutInMinutes": -1}')),
    ).toBe(15);
    expect(console.error).toHaveBeenCalledTimes(2);
  });

  it('can be set for tests', () => {
    expect(readConfig({ ROBOT_WEB_IDLE_MINUTES: '0.1' }).idleMinutes).toBe(0.1);
    expect(() => readConfig({ ROBOT_WEB_IDLE_MINUTES: 'x' })).toThrow(
      'not 0 or more',
    );
  });
});
