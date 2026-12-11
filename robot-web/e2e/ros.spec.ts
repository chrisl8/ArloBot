import type { Page } from '@playwright/test';
import { expect, test } from './robotServer.ts';

const strip = (page: Page) => page.getByRole('banner', { name: 'Status' });
const button = (page: Page, name: string) =>
  page.getByRole('button', { name, exact: true });

test.beforeEach(async ({ page, robot }) => {
  await page.goto(`${robot.url}/diagnostics`);
  await expect(strip(page)).toContainText('ROS running');
});

test('stops ROS after asking, and starts it again stopped', async ({
  page,
  robot,
}) => {
  await button(page, 'Stop ROS').click();
  await button(page, 'Cancel').click();
  await expect(strip(page)).toContainText('ROS running');

  await button(page, 'Stop ROS').click();
  // The question must not cover STOP.
  await button(page, 'STOP').click({ trial: true });
  await button(page, 'Yes, stop ROS').click();
  await expect(strip(page)).toContainText('ROS stopping');
  await expect(strip(page)).toContainText('ROS not running');
  await expect(
    page.getByText('The robot will start stopped', { exact: false }),
  ).toBeVisible();

  await page.goto(`${robot.url}/drive`);
  await button(page, 'Start ROS').click();
  await expect(strip(page)).toContainText('ROS starting');
  await expect(strip(page)).toContainText('ROS running');
  await expect(page.getByText('Robot is stopped')).toBeVisible();
  await expect(button(page, 'Start ROS')).toBeHidden();
});

test('a double tap on Stop ROS does not stop it', async ({ page }) => {
  await button(page, 'Stop ROS').dblclick({ position: { x: 20, y: 20 } });
  await page.waitForTimeout(700);
  await expect(strip(page)).toContainText('ROS running');
  await expect(page.getByText('Ready')).toBeVisible();
});

test('STOP works during a slow start, which can be stopped', async ({
  page,
  robot,
}) => {
  await robot.control({ ros: false, slowStart: true });
  await button(page, 'Start ROS').click();
  await expect(strip(page)).toContainText('ROS starting');
  await button(page, 'STOP').click();
  await expect(
    page.getByText('The robot will start stopped', { exact: false }),
  ).toBeVisible();
  await button(page, 'Stop ROS').click();
  await button(page, 'Yes, stop ROS').click();
  await expect(strip(page)).toContainText('ROS not running');
});

test('shows why a start failed, and can try again', async ({ page, robot }) => {
  await robot.control({ ros: false, failStart: true });
  await button(page, 'Start ROS').click();
  await expect(strip(page)).toContainText('ROS failed');
  await expect(page.getByLabel('End of the ROS log')).toContainText(
    'RPLIDAR missing!',
  );

  await robot.control({ failStart: false });
  await button(page, 'Start ROS').click();
  await expect(strip(page)).toContainText('ROS running');
  await expect(page.getByLabel('End of the ROS log')).toBeHidden();
});

test('stops ROS when the robot does not answer STOP', async ({
  page,
  robot,
}) => {
  await robot.control({ silent: true });
  await button(page, 'Stop ROS').click();
  await button(page, 'Yes, stop ROS').click();
  await expect(strip(page)).toContainText('ROS not running');
  await expect(
    page.getByText('The robot did not stop: no answer'),
  ).toBeVisible();
});

test('shuts the computer down after asking, with STOP pressed', async ({
  page,
}) => {
  const power = page.getByRole('region', { name: 'Power' });
  await button(page, 'Shut down').click();
  await button(page, 'Cancel').click();
  await expect(power).not.toContainText('Shutting down');

  await button(page, 'Shut down').click();
  // The question must not cover STOP.
  await button(page, 'STOP').click({ trial: true });
  await button(page, 'Yes, shut down').click();
  await expect(power).toContainText('Shutting down');
  await expect(page.getByText('Robot is stopped')).toBeVisible();
});
