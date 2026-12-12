import { createServer } from 'node:http';
import type { AddressInfo } from 'node:net';
import { join } from 'node:path';
import express from 'express';
import { IdleTimeout } from './brain/IdleTimeout.ts';
import { Jobs } from './brain/Jobs.ts';
import type { Config } from './config.ts';
import { Gateway } from './gateway/Gateway.ts';
import { simulatorRoutes } from './gateway/simulatorRoutes.ts';
import { connectToRos } from './robot/connectToRos.ts';
import { Drive } from './robot/Drive.ts';
import { EmergencyStop } from './robot/EmergencyStop.ts';
import { MapControl } from './robot/MapControl.ts';
import { MapFeed } from './robot/MapFeed.ts';
import { MapFiles } from './robot/MapFiles.ts';
import { Navigation } from './robot/Navigation.ts';
import { RosControl } from './robot/RosControl.ts';
import { RosRobot } from './robot/RosRobot.ts';
import { SensorFeed } from './robot/SensorFeed.ts';
import {
  ShutDown,
  SimulatedComputer,
  SystemdComputer,
} from './robot/ShutDown.ts';
import { SimulatedRobot } from './robot/SimulatedRobot.ts';
import { SimulatedRosService } from './robot/SimulatedRosService.ts';
import { StateStore } from './robot/StateStore.ts';
import { StopFile } from './robot/StopFile.ts';
import { SystemdRosService } from './robot/SystemdRosService.ts';
import { WaypointControl } from './robot/WaypointControl.ts';

const webFolder = join(import.meta.dirname, '../../web/dist');

export async function startApp(config: Config) {
  const stopFile = new StopFile(config.stateFolder);
  const robot =
    config.robot === 'ros'
      ? new RosRobot(await connectToRos())
      : new SimulatedRobot(stopFile);
  const state = new StateStore(robot);
  const mapFeed = new MapFeed(robot);
  const sensorFeed = new SensorFeed(robot);
  const emergencyStop = new EmergencyStop(robot, state, stopFile);
  const navigation = new Navigation(robot, state, () => drive.active);
  const drive: Drive = new Drive(robot, state, navigation);
  const mapFiles = new MapFiles(config.mapFolder, config.waypointFolder);
  const waypointControl = new WaypointControl(state, mapFiles);
  const mapControl = new MapControl(
    robot,
    state,
    mapFiles,
    mapFeed,
    navigation,
    drive,
  );
  const rosControl = new RosControl(
    robot instanceof SimulatedRobot
      ? new SimulatedRosService(robot)
      : new SystemdRosService(),
    robot,
    state,
    emergencyStop,
  );
  const idleTimeout = new IdleTimeout(
    robot,
    state,
    rosControl,
    config.idleMinutes,
  );
  const jobs = new Jobs(
    state,
    navigation,
    waypointControl,
    robot,
    () => drive.active,
  );
  idleTimeout.isBusy = () => jobs.busy;
  const shutDown = new ShutDown(
    robot instanceof SimulatedRobot
      ? new SimulatedComputer()
      : new SystemdComputer(),
    emergencyStop,
  );

  const app = express();
  app.disable('x-powered-by');
  if (robot instanceof SimulatedRobot) {
    app.use('/simulator', simulatorRoutes(robot));
  }
  app.use(express.static(webFolder));
  // Every other page address is a screen in the web app.
  app.get('/{*path}', (_request, response) => {
    response.sendFile(join(webFolder, 'index.html'));
  });

  const http = createServer(app);
  const gateway = new Gateway(
    http,
    state,
    mapFeed,
    emergencyStop,
    drive,
    navigation,
    mapControl,
    waypointControl,
    rosControl,
    sensorFeed,
    shutDown,
    idleTimeout,
    jobs,
  );
  await new Promise<void>((resolve, reject) => {
    http.once('error', reject);
    http.listen(config.port, config.host, resolve);
  });
  robot.start();
  rosControl.begin();

  return {
    port: (http.address() as AddressInfo).port,
    async close() {
      await gateway.close(); // Also closes the HTTP server
      idleTimeout.close();
      jobs.close();
      rosControl.close();
      mapControl.close();
      waypointControl.close();
      drive.close();
      await navigation.close();
      emergencyStop.close();
      robot.close();
      mapFeed.close();
      sensorFeed.close();
      state.close();
    },
  };
}
