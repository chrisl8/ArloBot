import { createServer } from 'node:http';
import type { AddressInfo } from 'node:net';
import { join } from 'node:path';
import express from 'express';
import type { Config } from './config.ts';
import { Gateway } from './gateway/Gateway.ts';
import { simulatorRoutes } from './gateway/simulatorRoutes.ts';
import { Drive } from './robot/Drive.ts';
import { EmergencyStop } from './robot/EmergencyStop.ts';
import { SimulatedRobot } from './robot/SimulatedRobot.ts';
import { StateStore } from './robot/StateStore.ts';
import { StopFile } from './robot/StopFile.ts';

const webFolder = join(import.meta.dirname, '../../web/dist');

export async function startApp(config: Config) {
  const stopFile = new StopFile(config.stateFolder);
  // The real robot comes in the next step. It must not get the simulator routes.
  const robot = new SimulatedRobot(stopFile);
  const state = new StateStore(robot);
  const emergencyStop = new EmergencyStop(robot, state, stopFile);
  const drive = new Drive(robot, state);

  const app = express();
  app.disable('x-powered-by');
  app.use('/simulator', simulatorRoutes(robot));
  app.use(express.static(webFolder));
  // Every other page address is a screen in the web app.
  app.get('/{*path}', (_request, response) => {
    response.sendFile(join(webFolder, 'index.html'));
  });

  const http = createServer(app);
  const gateway = new Gateway(http, state, emergencyStop, drive);
  await new Promise<void>((resolve, reject) => {
    http.once('error', reject);
    http.listen(config.port, config.host, resolve);
  });
  robot.start();

  return {
    port: (http.address() as AddressInfo).port,
    robot,
    async close() {
      await gateway.close(); // Also closes the HTTP server
      drive.close();
      emergencyStop.close();
      robot.close();
      state.close();
    },
  };
}
