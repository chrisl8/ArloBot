import { simulatorControlsSchema } from '@robot-web/shared';
import express, { type Router } from 'express';
import type { SimulatedRobot } from '../robot/SimulatedRobot.ts';

/** Lets the dev panel and the tests operate the simulated robot. */
export function simulatorRoutes(robot: SimulatedRobot): Router {
  const router = express.Router();
  router.use(express.json());
  router.get('/', (_request, response) => {
    response.json(robot.controls);
  });
  router.post('/', (request, response) => {
    const changes = simulatorControlsSchema.partial().safeParse(request.body);
    if (!changes.success) {
      response.status(400).json({ error: changes.error.message });
      return;
    }
    robot.control(changes.data);
    response.json(robot.controls);
  });
  return router;
}
