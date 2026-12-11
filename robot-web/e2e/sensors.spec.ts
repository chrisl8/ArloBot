import type { Page } from '@playwright/test';
import { expect, test } from './robotServer.ts';

const table = (page: Page, title: string) =>
  page
    .getByRole('heading', { name: title })
    .locator('xpath=ancestor::*[@data-slot="card"][1]');
const row = (page: Page, title: string, name: string) =>
  table(page, title).getByRole('row', { name: new RegExp(`^\\d+ ${name} `) });

test.beforeEach(async ({ page, robot }) => {
  await page.goto(`${robot.url}/diagnostics`);
  await page.getByRole('link', { name: 'Sensors' }).click();
  await expect(page).toHaveURL(/\/diagnostics\/sensors$/);
  await expect(
    page.getByRole('img', { name: /sensors seen from above/ }),
  ).toBeVisible();
});

test('shows every sensor, and marks one that is stuck', async ({
  page,
  robot,
}, testInfo) => {
  test.setTimeout(60_000);
  await robot.control({ stuckSensor: true, noisySensor: true });
  const stuck = row(page, 'PING sensors (ultrasonic)', 'Front near right');
  await expect(stuck).toContainText('21');
  await expect(
    table(page, 'PING sensors (ultrasonic)').getByRole('row'),
  ).toHaveCount(11);
  await expect(row(page, 'IR sensors', 'Front near left')).toContainText(
    'Jumping',
    {
      timeout: 10_000,
    },
  );
  // Driving makes the others change.
  await robot.control({ driving: true });
  await page.waitForTimeout(2000);
  await robot.control({ driving: false });
  await expect(stuck).toContainText('Stuck', { timeout: 30_000 });
  await expect(
    row(page, 'PING sensors (ultrasonic)', 'Front center'),
  ).not.toContainText('Stuck');
  await page.getByRole('button', { name: /^PING 4, Front near right/ }).click();
  await expect(stuck).toHaveAttribute('aria-selected', 'true');
  await page.screenshot({ path: testInfo.outputPath('sensors.png') });
  await table(page, 'PING sensors (ultrasonic)').screenshot({
    path: testInfo.outputPath('ping.png'),
  });
  await table(page, 'IR sensors').screenshot({
    path: testInfo.outputPath('ir.png'),
  });
});

test('lights a pressed button, and shows the LEDs', async ({ page, robot }) => {
  await robot.control({ buttonHeld: true });
  const button = page.locator('li', { hasText: 'Button 1' });
  await expect(button).toHaveAttribute('data-pressed', 'true');
  await robot.control({ buttonHeld: false });
  await expect(button).toHaveAttribute('data-pressed', 'false');
  await expect(button).toContainText(/Pressed \d+ s ago/);

  const led = page.locator('li', { hasText: 'Left green' });
  await expect(led).toContainText('On');
  await robot.control({ obstacle: true });
  await expect(led).toContainText('Off');
  // twoflower's board sets all its LEDs itself.
  await expect(page.getByRole('switch')).toHaveCount(0);
});

test('shows nothing old when the robot stops reporting', async ({
  page,
  robot,
}) => {
  await expect(page.getByText('PING sensors (ultrasonic)')).toBeVisible();
  await robot.control({ silent: true });
  await expect(
    page.getByText('Unknown: the robot is not reporting this.').first(),
  ).toBeVisible();
  await expect(page.getByText('PING sensors (ultrasonic)')).toBeHidden();
});

test('STOP works here', async ({ page }) => {
  const stop = page.getByRole('button', { name: 'STOP', exact: true });
  await expect(stop).toBeInViewport({ ratio: 1 });
  await stop.click();
  await expect(page.getByText('Robot is stopped')).toBeVisible();
});
