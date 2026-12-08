import type { Locator, Page } from '@playwright/test';
import { expect, test } from './robotServer.ts';

const speed = (page: Page) => page.getByLabel('Speed', { exact: true });
const joystick = (page: Page) => page.getByLabel('Joystick');
const STOPPED = '0.00 m/s';

const stop = (page: Page) =>
  page.getByRole('button', { name: 'STOP', exact: true });

async function center(locator: Locator) {
  const box = await locator.boundingBox();
  if (!box) throw new Error('It is not visible');
  return { x: box.x + box.width / 2, y: box.y + box.height / 2 };
}

/** Holds the joystick fully forward. */
async function push(page: Page) {
  const { x, y } = await center(joystick(page));
  await page.mouse.move(x, y);
  await page.mouse.down();
  await page.mouse.move(x, y - 200);
}

test.beforeEach(async ({ page, robot }) => {
  await page.goto(`${robot.url}/drive`);
  await expect(page.getByText('Ready')).toBeVisible();
});

test('drives while held, at the chosen speed, and stops when let go', async ({
  page,
}) => {
  await push(page);
  await expect(speed(page)).toHaveText('0.15 m/s');
  await page.waitForTimeout(1500);
  await expect(speed(page)).toHaveText('0.15 m/s');
  await page.mouse.up();
  await expect(speed(page)).toHaveText(STOPPED);

  await page.getByRole('button', { name: 'Fast' }).click();
  await push(page);
  await expect(speed(page)).toHaveText('0.50 m/s');
  await page.mouse.up();
  await expect(speed(page)).toHaveText(STOPPED);
});

test('STOP works with a second finger, and Resume does not move the robot', async ({
  page,
  isMobile,
}) => {
  test.skip(!isMobile, 'Needs a touch screen');
  const thumb = await center(joystick(page));
  const stopButton = await center(stop(page));
  const held = { x: thumb.x, y: thumb.y - 80, id: 1 };
  const cdp = await page.context().newCDPSession(page);
  const touch = (
    type: 'touchStart' | 'touchMove' | 'touchEnd',
    touchPoints: { x: number; y: number; id: number }[],
  ) => cdp.send('Input.dispatchTouchEvent', { type, touchPoints });

  await touch('touchStart', [{ ...thumb, id: 1 }]);
  await touch('touchMove', [held]);
  await expect(speed(page)).not.toHaveText(STOPPED);
  await touch('touchStart', [held, { ...stopButton, id: 2 }]);
  await expect(page.getByText('Robot is stopped')).toBeVisible();
  await expect(speed(page)).toHaveText(STOPPED);
  // This lifts the listed finger. The thumb stays down.
  await touch('touchEnd', [{ ...stopButton, id: 2 }]);

  // Another browser could resume while the thumb is still there.
  await page.getByRole('button', { name: 'Resume' }).press('Enter');
  await expect(page.getByText('Ready')).toBeVisible();
  await touch('touchMove', [{ ...held, y: held.y + 5 }]);
  await page.waitForTimeout(1000);
  await expect(speed(page)).toHaveText(STOPPED);
  await touch('touchEnd', []);
});

test('stops when the page is closed', async ({ page, robot, context }) => {
  const other = await context.newPage();
  await other.goto(`${robot.url}/drive`);
  await page.bringToFront();
  await push(page);
  await expect(speed(other)).toHaveText('0.15 m/s');
  await page.close();
  await expect(speed(other)).toHaveText(STOPPED);
});

test('stops when the page loses focus, is hidden or shows another screen', async ({
  page,
}) => {
  for (const event of ['blur', 'visibilitychange']) {
    await push(page);
    await expect(speed(page)).toHaveText('0.15 m/s');
    await page.evaluate((name) => {
      (name === 'blur' ? window : document).dispatchEvent(new Event(name));
    }, event);
    await expect(speed(page)).toHaveText(STOPPED);
    await page.mouse.move(5, 5);
    await page.waitForTimeout(300);
    await expect(speed(page)).toHaveText(STOPPED);
    await page.mouse.up();
  }

  await push(page);
  await expect(speed(page)).toHaveText('0.15 m/s');
  await page.getByRole('link', { name: 'Diagnostics' }).press('Enter');
  await expect(page.getByText(STOPPED)).toBeVisible();
});

test('a lost connection stops driving, and it does not start again by itself', async ({
  page,
  robot,
}) => {
  await push(page);
  await expect(speed(page)).toHaveText('0.15 m/s');
  await robot.kill();
  await expect(page.getByText('No connection to the robot')).toBeVisible();
  await robot.start();
  await expect(page.getByText('Ready')).toBeVisible();
  await page.waitForTimeout(1000);
  await expect(speed(page)).toHaveText(STOPPED);
});

test('commands held up by a frozen server do not move the robot later', async ({
  page,
  robot,
}) => {
  await push(page);
  await expect(speed(page)).toHaveText('0.15 m/s');
  robot.freeze();
  await page.waitForTimeout(1500);
  await page.mouse.up();
  robot.unfreeze();
  await expect(speed(page)).toHaveText(STOPPED);
  await page.waitForTimeout(500);
  await expect(speed(page)).toHaveText(STOPPED);
});

test('a joystick held through a long freeze has to be let go first', async ({
  page,
  robot,
}) => {
  await push(page);
  await expect(speed(page)).toHaveText('0.15 m/s');
  robot.freeze();
  await page.waitForTimeout(2000);
  robot.unfreeze();
  await expect(page.getByText('Let go of the joystick first')).toBeVisible();
  await expect(speed(page)).toHaveText(STOPPED);
  await page.mouse.up();
  await push(page);
  await expect(speed(page)).toHaveText('0.15 m/s');
  await page.mouse.up();
});

test('tells a second browser that somebody else is driving', async ({
  page,
  robot,
  browser,
}) => {
  const other = await (await browser.newContext()).newPage();
  await other.goto(`${robot.url}/drive`);
  await expect(other.getByText('Ready')).toBeVisible();
  await push(page);
  await expect(speed(page)).toHaveText('0.15 m/s');
  await push(other);
  await expect(other.getByText('Somebody else is driving')).toBeVisible();
  await expect(speed(page)).toHaveText('0.15 m/s');
  await other.context().close();
});

test('takes over from navigation, and the robot stays put afterwards', async ({
  page,
  robot,
}) => {
  await robot.control({ navigating: true });
  await expect(speed(page)).toHaveText('0.30 m/s');
  await push(page);
  await expect(speed(page)).toHaveText('0.15 m/s');
  await page.mouse.up();
  await page.waitForTimeout(1500);
  await expect(speed(page)).toHaveText(STOPPED);
});

test('says why the robot does not move', async ({ page, robot }) => {
  await robot.control({ obstacle: true });
  await expect(page.getByText("Blocked ahead, can't go forward")).toBeVisible();
  await robot.control({ obstacle: false, ros: false });
  await expect(page.getByText('ROS is not running')).toBeVisible();
  await expect(joystick(page)).toHaveAttribute('aria-disabled', 'true');
});
