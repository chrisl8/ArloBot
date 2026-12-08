import type { Page } from '@playwright/test';
import { expect, test } from './robotServer.ts';

const stop = (page: Page) =>
  page.getByRole('button', { name: 'STOP', exact: true });
const resume = (page: Page) => page.getByRole('button', { name: 'Resume' });
const reading = (page: Page, name: string) =>
  page
    .locator('dl > div')
    .filter({ has: page.getByText(name, { exact: true }) })
    .locator('dd');
const speed = (page: Page) => reading(page, 'Speed');

test.beforeEach(async ({ page, robot }) => {
  await page.goto(`${robot.url}/diagnostics`);
  await expect(page.getByText('Ready')).toBeVisible();
});

test('stops a moving robot, and Resume does not move it', async ({
  page,
  robot,
}) => {
  await robot.control({ navigating: true });
  await expect(speed(page)).toHaveText('0.30 m/s');
  await stop(page).click();
  await expect(page.getByText('Robot is stopped')).toBeVisible();
  await expect(speed(page)).toHaveText('0.00 m/s');

  await resume(page).click();
  await expect(page.getByText('Ready')).toBeVisible();
  await page.waitForTimeout(1500);
  await expect(speed(page)).toHaveText('0.00 m/s');
});

test('pressing STOP repeatedly never releases the robot', async ({ page }) => {
  const box = await stop(page).boundingBox();
  if (!box) throw new Error('STOP is not visible');
  // Press the same place on the screen, whatever is there by then.
  for (let i = 0; i < 6; i += 1) {
    await page.mouse.click(box.x + box.width / 2, box.y + box.height / 2);
    await page.waitForTimeout(150);
  }
  await expect(page.getByText('Robot is stopped')).toBeVisible();
  expect(await stop(page).boundingBox()).toEqual(box);
});

test('says when a stop is not confirmed, and does not offer Resume', async ({
  page,
  robot,
}) => {
  await robot.control({ ignoreStop: true, driving: true });
  await stop(page).click();
  await expect(page.getByText('Stop not confirmed')).toBeVisible();
  await expect(resume(page)).toBeHidden();
  await expect(stop(page)).toBeEnabled();

  await robot.control({ ignoreStop: false });
  await expect(page.getByText('Robot is stopped')).toBeVisible();
});

test('says when the robot does not answer a stop', async ({ page, robot }) => {
  await robot.control({ silent: true });
  await stop(page).click();
  await expect(page.getByText('The robot did not stop')).toBeVisible();
  await expect(page.getByText('Stop not confirmed')).toBeVisible();
  // Once the repeated stop works, the old failure goes away.
  await robot.control({ silent: false });
  await expect(page.getByText('Robot is stopped')).toBeVisible();
  await expect(page.getByText('The robot did not stop')).toBeHidden();
});

test('shows unknown instead of old values when ROS stops', async ({
  page,
  robot,
}) => {
  await expect(page.getByText('13.2 V')).toBeVisible();
  await robot.control({ ros: false });
  await expect(page.getByText('ROS not running')).toBeVisible();
  await expect(page.getByText('Stop unknown')).toBeVisible();
  await expect(page.getByText('13.2 V')).toBeHidden();
  await expect(speed(page)).toBeHidden();
  await expect(page.getByText('Unknown: the robot')).toHaveCount(3);
});

test('says that STOP will not work when the server is gone, and sends nothing later', async ({
  page,
  robot,
}) => {
  await robot.kill();
  await expect(page.getByText("No connection, STOP won't work")).toBeVisible();
  await expect(stop(page)).toBeDisabled();
  await stop(page).click({ force: true });
  await robot.start();
  await expect(page.getByText('Ready')).toBeVisible();
  await page.waitForTimeout(1500);
  await expect(page.getByText('Ready')).toBeVisible();
});

test('notices a server that has frozen', async ({ page, robot }) => {
  robot.freeze();
  await expect(page.getByText("No connection, STOP won't work")).toBeVisible({
    timeout: 8000,
  });
});

test('is still stopped after the server restarts', async ({ page, robot }) => {
  await stop(page).click();
  await expect(page.getByText('Robot is stopped')).toBeVisible();
  await robot.kill();
  await expect(page.getByText('Not connected')).toBeVisible();
  await robot.start();
  await robot.control({ driving: true });
  await expect(page.getByText('Robot is stopped')).toBeVisible();
  await expect(speed(page)).toHaveText('0.00 m/s');
});

test('STOP works on every screen', async ({ page }) => {
  for (const name of ['Drive', 'Map', 'Tasks', 'Diagnostics']) {
    await page.getByRole('link', { name }).click();
    await expect(page.getByRole('heading', { name, level: 1 })).toBeVisible();
    await expect(stop(page)).toBeInViewport({ ratio: 1 });
    await stop(page).click();
    await expect(page.getByText('Robot is stopped')).toBeVisible();
    await resume(page).click();
    await expect(page.getByText('Ready')).toBeVisible();
  }
});

test('warns about a low battery', async ({ page, robot }) => {
  await robot.control({ batteryLow: true });
  await expect(page.getByRole('banner')).toContainText('11.2 V');
  await expect(page.getByLabel('Status')).toHaveCount(1);
});
