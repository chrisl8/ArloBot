import type { Page } from '@playwright/test';
import { expect, test } from './robotServer.ts';

const canvas = (page: Page) => page.getByRole('img', { name: 'Map' });
const position = (page: Page) => page.getByLabel('Position');

/** How much of the canvas has something on it, from 0 to 1. */
const drawn = (page: Page) =>
  canvas(page).evaluate((element: HTMLCanvasElement) => {
    const { data } = element
      .getContext('2d')!
      .getImageData(0, 0, element.width, element.height);
    let count = 0;
    for (let i = 3; i < data.length; i += 4) {
      if (data[i] !== 0) count += 1;
    }
    return count / (data.length / 4);
  });

test.beforeEach(async ({ page, robot }) => {
  await page.goto(`${robot.url}/map`);
  await expect(position(page)).toHaveText('0.0, 0.0 m, 0°');
  await expect.poll(() => drawn(page)).toBeGreaterThan(0.1);
});

test('shows the map, and where the robot is while it drives', async ({
  page,
  robot,
}, testInfo) => {
  await robot.control({ driving: true });
  await expect(position(page)).toHaveText(/^[2-3]\.\d, 0.0 m, 0°/, {
    timeout: 10_000,
  });
  await robot.control({ driving: false });
  await page.screenshot({ path: testInfo.outputPath('map.png') });
});

test('zooms, moves and shows the whole map again', async ({ page }) => {
  const whole = await drawn(page);
  await page.getByRole('button', { name: 'Centre on the robot' }).click();
  const box = await canvas(page).boundingBox();
  if (!box) throw new Error('It is not visible');
  const x = box.x + box.width / 2;
  const y = box.y + box.height / 2;
  await page.mouse.move(x, y);
  // Far away, so that there is nothing left to see.
  for (let i = 0; i < 12; i += 1) {
    await page.mouse.move(box.x + box.width - 5, y);
    await page.mouse.down();
    await page.mouse.move(box.x + 5, y);
    await page.mouse.up();
  }
  await expect.poll(() => drawn(page)).toBe(0);
  await page.getByRole('button', { name: 'Show the whole map' }).click();
  await expect.poll(() => drawn(page)).toBeCloseTo(whole, 1);
});

test('never shows an old position or map', async ({ page, robot }) => {
  await robot.control({ lidarSilent: true });
  await expect(
    page.getByText("The robot doesn't know where it is"),
  ).toBeVisible();
  await expect(position(page)).toHaveText('–');
  await robot.control({ lidarSilent: false });
  await expect(position(page)).toHaveText('0.0, 0.0 m, 0°');
  await robot.control({ ros: false });
  await expect(
    page.getByText('ROS is not running', { exact: true }),
  ).toBeVisible();
  await expect.poll(() => drawn(page)).toBe(0);
});

test('comes back after a lost connection', async ({ page, robot }) => {
  await robot.kill();
  await expect(
    page.getByRole('main').getByText('No connection to the robot'),
  ).toBeVisible();
  await expect.poll(() => drawn(page)).toBe(0);
  await robot.start();
  await expect
    .poll(() => drawn(page), { timeout: 10_000 })
    .toBeGreaterThan(0.1);
});
