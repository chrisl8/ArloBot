import { startApp } from './app.ts';
import { readConfig } from './config.ts';

const config = readConfig(process.env);
const app = await startApp(config);
console.log(
  `${config.robot === 'ros' ? 'Real' : 'Simulated'} robot at http://${config.host}:${app.port}/`,
);

for (const signal of ['SIGINT', 'SIGTERM'] as const) {
  process.once(signal, () => {
    void app.close().then(() => process.exit(0));
  });
}
