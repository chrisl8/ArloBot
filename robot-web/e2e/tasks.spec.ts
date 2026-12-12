import type { Page } from '@playwright/test';
import { expect, test } from './robotServer.ts';

const button = (page: Page, name: string) =>
  page.getByRole('button', { name, exact: true });
const now = (page: Page) => page.getByRole('region', { name: 'Now' });
const canvas = (page: Page) => page.getByRole('img', { name: 'Map' });
const screen = (page: Page, name: string) =>
  page.getByRole('navigation').getByRole('link', { name }).first().click();

/** A saved map with the waypoint Kitchen, a metre or two ahead of Home. */
async function prepareMap(page: Page, url: string) {
  await page.goto(`${url}/map`);
  await expect(page.getByLabel('Position')).toHaveText('0.0, 0.0 m, 0°');
  await button(page, 'Maps').click();
  await page.getByLabel('Name of the map').fill('house');
  await button(page, 'Save').click();
  await expect(page.getByText('Saved as house')).toBeVisible();
  await button(page, 'Maps').click();
  await button(page, 'Centre on the robot').click();
  const box = await canvas(page).boundingBox();
  if (!box) throw new Error('It is not visible');
  await canvas(page).click({
    position: { x: box.width / 2 + 90, y: box.height / 2 },
  });
  await button(page, 'Waypoints').click();
  await page.getByLabel('Name of the waypoint').fill('Kitchen');
  await button(page, 'Save the marker').click();
  await expect(button(page, 'Kitchen')).toBeVisible();
  await button(page, 'Clear').click();
}

async function start(page: Page) {
  await button(page, 'Start').click();
  await expect(page.getByText('will drive by itself')).toBeVisible();
  await button(page, 'Yes, start').click();
}

test('says what is needed before a job can start', async ({ page, robot }) => {
  await page.goto(`${robot.url}/tasks`);
  await expect(now(page).getByText('No job is going on')).toBeVisible();
  await expect(page.getByText('Load a saved map first')).toBeVisible();
  await expect(button(page, 'Start')).toBeDisabled();
  await expect(
    page.getByRole('region', { name: 'Idle timeout' }).getByRole('status'),
  ).toHaveText(/^ROS stops in \d+:\d\d/);
});

test('wanders until STOP, and Resume does not continue it', async ({
  page,
  robot,
}, testInfo) => {
  await prepareMap(page, robot.url);
  await screen(page, 'Tasks');
  await page.getByLabel('Wait at each place').selectOption('10');
  await start(page);
  await expect(now(page).getByRole('status')).toHaveText(/Going to Kitchen/);
  await expect(now(page).getByRole('status')).toHaveText(
    /Waiting at Kitchen, 0:\d\d left/,
    { timeout: 20_000 },
  );
  await page.screenshot({ path: testInfo.outputPath('wander.png') });

  await screen(page, 'Map');
  await expect(page.getByLabel('Job', { exact: true })).toHaveText(/^Wander: /);
  await page.getByRole('button', { name: 'STOP', exact: true }).click();
  await screen(page, 'Tasks');
  await expect(page.getByLabel('How the last job ended')).toHaveText(
    'Wander: Ended, because the robot stopped',
  );
  await page.getByRole('button', { name: 'Resume' }).click();
  await expect(button(page, 'Start')).toBeEnabled();
  await page.waitForTimeout(12_000);
  await expect(now(page).getByText('No job is going on')).toBeVisible();
});

test('patrols the chosen stops in order, and remembers them', async ({
  page,
  robot,
}, testInfo) => {
  await prepareMap(page, robot.url);
  await screen(page, 'Tasks');
  await page.getByRole('radio', { name: 'Patrol' }).click();
  await expect(button(page, 'Start')).toBeDisabled();
  await button(page, 'Add Kitchen').click();
  await button(page, 'Add Home').click();
  await page.getByLabel('Wait at each place').selectOption('0');
  await page.screenshot({ path: testInfo.outputPath('patrol.png') });
  await start(page);
  await expect(now(page).getByRole('status')).toHaveText(
    'Going to Kitchen (stop 1 of 2)',
  );
  await expect(now(page).getByRole('status')).toHaveText(
    'Going to Home (stop 2 of 2)',
    { timeout: 20_000 },
  );
  await expect(page.getByLabel('How the last job ended')).toHaveText(
    'Patrol: Patrol done',
    { timeout: 20_000 },
  );

  await page.reload();
  await page.getByRole('radio', { name: 'Patrol' }).click();
  await expect(page.getByRole('list', { name: 'Stops' })).toHaveText(
    /Kitchen.*Home/,
  );
});

test('Cancel ends a job', async ({ page, robot }) => {
  await prepareMap(page, robot.url);
  await screen(page, 'Tasks');
  await start(page);
  await expect(now(page).getByRole('status')).toHaveText(/Going to Kitchen/);
  await now(page).getByRole('button', { name: 'Cancel' }).click();
  await expect(page.getByLabel('How the last job ended')).toHaveText(
    'Wander: Cancelled',
  );
});

test('stops ROS when idle, unless paused', async ({ page, robot }) => {
  await robot.kill();
  await robot.start({ ROBOT_WEB_IDLE_MINUTES: '0.1' });
  await page.goto(`${robot.url}/tasks`);
  const idle = page
    .getByRole('region', { name: 'Idle timeout' })
    .getByRole('status');
  await page.getByRole('switch', { name: /Keep ROS running/ }).click();
  await expect(idle).toHaveText(/^Paused until/);
  await page.waitForTimeout(8000);
  await expect(idle).toHaveText(/^Paused until/);
  await page.getByRole('switch', { name: /Keep ROS running/ }).click();
  await expect(idle).toHaveText(/^ROS stops in 0:0\d/);
  await expect(idle).toHaveText('ROS is not running', { timeout: 15_000 });
  await expect(
    page.getByText(/^ROS was stopped at .* after 0.1 minutes without driving$/),
  ).toBeVisible();
  await expect(page.getByRole('button', { name: 'Resume' })).toBeVisible();
});
