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
    page.getByText('The lidar is not running', { exact: false }),
  ).toBeVisible();
  await expect(page.getByLabel('Status')).toContainText('No lidar');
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

const marked = (page: Page) =>
  page.getByRole('button', { name: 'Go', exact: true });
const cancel = (page: Page) => page.getByRole('button', { name: 'Cancel' });

/** Taps a little to the right of the robot, after zooming in on it. */
async function tapAhead(page: Page) {
  await page.getByRole('button', { name: 'Centre on the robot' }).click();
  const box = await canvas(page).boundingBox();
  if (!box) throw new Error('It is not visible');
  await canvas(page).click({
    position: { x: box.width / 2 + 120, y: box.height / 2 },
  });
}

test('goes to a place on the map only after Go', async ({ page }, testInfo) => {
  await tapAhead(page);
  await expect(marked(page)).toBeEnabled();
  await page.waitForTimeout(1000);
  await expect(position(page)).toHaveText('0.0, 0.0 m, 0°');
  await page.screenshot({ path: testInfo.outputPath('marker.png') });
  await marked(page).click();
  await expect(page.getByText(/On the way, \d\.\d m left/)).toBeVisible();
  await page.waitForTimeout(1500);
  await page.screenshot({ path: testInfo.outputPath('going.png') });
  await expect(page.getByText('The robot has arrived')).toBeVisible({
    timeout: 20_000,
  });
  await expect(position(page)).toHaveText(/^(1\.[89]|2\.[01]), /);
});

test('the arrow chooses the direction', async ({ page }) => {
  await tapAhead(page);
  const box = await canvas(page).boundingBox();
  if (!box) throw new Error('It is not visible');
  const x = box.x + box.width / 2 + 120;
  const y = box.y + box.height / 2;
  await page.mouse.move(x + 48, y);
  await page.mouse.down();
  await page.mouse.move(x + 10, y - 40);
  await page.mouse.move(x, y - 60);
  await page.mouse.up();
  await marked(page).click();
  await expect(page.getByText('The robot has arrived')).toBeVisible({
    timeout: 20_000,
  });
  await expect(position(page)).toHaveText(/, (8|9)\d°$/);
});

test('Cancel ends the trip', async ({ page }) => {
  await tapAhead(page);
  await marked(page).click();
  await expect(page.getByText(/On the way/)).toBeVisible();
  await cancel(page).click();
  await expect(page.getByText('The trip was cancelled')).toBeVisible();
  await page.waitForTimeout(600);
  const place = await position(page).textContent();
  await page.waitForTimeout(1500);
  await expect(position(page)).toHaveText(place ?? '');
});

test('STOP ends the trip, and Resume does not start it again', async ({
  page,
}) => {
  await tapAhead(page);
  await marked(page).click();
  await expect(page.getByText(/On the way/)).toBeVisible();
  await page.getByRole('button', { name: 'STOP', exact: true }).click();
  await expect(page.getByText('The trip was cancelled')).toBeVisible();
  await tapAhead(page);
  await expect(marked(page)).toBeDisabled();
  await expect(page.getByText('Press Resume to drive')).toBeVisible();
  await page.getByRole('button', { name: 'Resume' }).click();
  await expect(marked(page)).toBeEnabled();
  const place = await position(page).textContent();
  await page.waitForTimeout(1500);
  await expect(position(page)).toHaveText(place ?? '');
});

test('a trip goes on without the page, and says why it failed', async ({
  page,
  robot,
}) => {
  await tapAhead(page);
  await marked(page).click();
  await expect(page.getByText(/On the way/)).toBeVisible();
  await page.goto('about:blank');
  await page.waitForTimeout(2000);
  await page.goto(`${robot.url}/map`);
  await expect(page.getByText('The robot has arrived')).toBeVisible({
    timeout: 20_000,
  });
  await robot.control({ noPath: true });
  await tapAhead(page);
  await marked(page).click();
  await expect(
    page.getByText(/did not get there: There is no way/),
  ).toBeVisible();
});

const button = (page: Page, name: string) =>
  page.getByRole('button', { name, exact: true });
const currentMap = (page: Page) => page.getByLabel('Current map');

async function saveMap(page: Page, name: string) {
  await button(page, 'Maps').click();
  await page.getByLabel('Name of the map').fill(name);
  await button(page, 'Save').click();
  await expect(page.getByText(`Saved as ${name}`)).toBeVisible();
}

test('saves a map, and loads it after ROS was restarted', async ({
  page,
  robot,
}, testInfo) => {
  await expect(currentMap(page)).toHaveText('This map is not saved');
  await saveMap(page, 'house');
  await expect(currentMap(page)).toHaveText(/^Adding to house/);
  await page.screenshot({ path: testInfo.outputPath('maps.png') });
  await robot.control({ ros: false });
  await robot.control({ ros: true });
  await expect(currentMap(page)).toHaveText('This map is not saved');
  await button(page, 'Load house').click();
  await expect(page.getByText('will be lost')).toBeVisible();
  await button(page, 'Yes, load it').click();
  await expect(currentMap(page)).toHaveText('Using house');
  await expect(page.getByText('line up with the walls')).toBeVisible();
  await expect.poll(() => drawn(page)).toBeGreaterThan(0.1);
  await page.screenshot({ path: testInfo.outputPath('loaded.png') });
});

test('the user can show the robot where it is', async ({
  page,
  robot,
}, testInfo) => {
  await saveMap(page, 'house');
  await robot.control({ driving: true });
  await expect(position(page)).toHaveText(/^2\.\d/, { timeout: 10_000 });
  await robot.control({ driving: false });
  await page.waitForTimeout(600);
  await robot.control({ ros: false });
  await robot.control({ ros: true });
  await button(page, 'Load house').click();
  await button(page, 'Yes, load it').click();
  await expect(currentMap(page)).toHaveText('Using house');
  await expect(position(page)).toHaveText(/^-?0\.0, /); // It isn't there
  await button(page, 'Centre on the robot').click();
  await button(page, 'Wrong place?').click();
  await expect(button(page, 'STOP')).toBeInViewport();
  // The marker is in the middle, and the first tap may only be a little off.
  const box = await canvas(page).boundingBox();
  if (!box) throw new Error('It is not visible');
  await canvas(page).click({
    position: { x: box.width / 2 + 125, y: box.height / 2 },
  });
  await page.screenshot({ path: testInfo.outputPath('placing.png') });
  await button(page, 'The robot is here').click();
  await expect(page.getByText(/^Check that the lidar points/)).toBeVisible();
  await expect(currentMap(page)).toHaveText('Using house');
  await expect(position(page)).toHaveText(/^2\.\d, 0\.0 m/);
});

test('asks before replacing or deleting a map', async ({ page }) => {
  await saveMap(page, 'house');
  await button(page, 'Save').click();
  await expect(page.getByText('This replaces the saved map')).toBeVisible();
  await button(page, 'Yes, replace it').click();
  await expect(page.getByText('Saved as house')).toBeVisible();
  await expect(button(page, 'Delete house')).toBeDisabled();
  await button(page, 'New map').click();
  await button(page, 'Yes, start a new map').click();
  await expect(currentMap(page)).toHaveText('This map is not saved');
  await button(page, 'Maps').click();
  await button(page, 'Delete house').click();
  await button(page, 'Yes, delete it').click();
  await expect(page.getByText('There are no saved maps')).toBeVisible();
});

test('says when saving or loading fails, and STOP works meanwhile', async ({
  page,
  robot,
}) => {
  await robot.control({ failSave: true });
  await button(page, 'Maps').click();
  await page.getByLabel('Name of the map').fill('not valid');
  await expect(button(page, 'Save')).toBeDisabled();
  await page.getByLabel('Name of the map').fill('house');
  await button(page, 'Save').click();
  await expect(page.getByText('did not write the map')).toBeVisible();
  await robot.control({ failSave: false });
  await button(page, 'Save').click();
  await expect(page.getByText('Saved as house')).toBeVisible();
  await robot.control({ lidarSilent: true });
  await button(page, 'Load house').click();
  await button(page, 'Yes, load it').click();
  await expect(currentMap(page)).toHaveText('Loading the map');
  await button(page, 'STOP').click();
  await expect(button(page, 'Resume')).toBeVisible();
  await expect(page.getByText('did not find its position')).toBeVisible({
    timeout: 15_000,
  });
  await expect(currentMap(page)).toHaveText('Unknown map. Load one again');
});

test('continues a loaded map, and forgets the marker of the old one', async ({
  page,
}) => {
  await saveMap(page, 'house');
  await button(page, 'Load house').click();
  await button(page, 'Yes, load it').click();
  await expect(currentMap(page)).toHaveText('Using house');
  await canvas(page).click();
  await expect(button(page, 'Go')).toBeVisible();
  await button(page, 'Maps').click();
  // Nothing is lost, so it doesn't ask.
  await button(page, 'Continue mapping').click();
  await expect(currentMap(page)).toHaveText(/^Adding to house/);
  await expect(button(page, 'Go')).toBeHidden();
  await expect(button(page, 'Wrong place?')).toBeHidden();
});

test('saves a waypoint and goes there', async ({ page }, testInfo) => {
  await button(page, 'Waypoints').click();
  await expect(page.getByText('belong to a saved map')).toBeVisible();
  await saveMap(page, 'house');
  await button(page, 'Maps').click();
  await button(page, 'Centre on the robot').click();
  const box = await canvas(page).boundingBox();
  if (!box) throw new Error('It is not visible');
  await canvas(page).click({
    position: { x: box.width / 2 + 90, y: box.height / 2 },
  });
  await page.getByLabel('Name of the waypoint').fill('Kitchen');
  await button(page, 'Save the marker').click();
  await expect(button(page, 'Kitchen')).toBeVisible();
  await expect(button(page, 'Delete Home')).toBeHidden();
  await page.screenshot({ path: testInfo.outputPath('waypoints.png') });

  await button(page, 'Clear').click();
  await button(page, 'Kitchen').click();
  await expect(position(page)).toHaveText(/^0\.0/); // Not before Go
  await button(page, 'Go').click();
  await expect(page.getByText('The robot has arrived')).toBeVisible({
    timeout: 20_000,
  });
  await expect(position(page)).toHaveText(/^1\.\d/);

  // Home can be moved to where the robot is, after a question.
  await button(page, 'Waypoints').click();
  await page.getByLabel('Name of the waypoint').fill('Home');
  await button(page, 'Save where the robot is').click();
  await button(page, 'Yes, replace it').click();
  await button(page, 'Delete Kitchen').click();
  await button(page, 'Yes, delete it').click();
  await expect(button(page, 'Kitchen')).toBeHidden();
  await button(page, 'Home').click();
  await expect(button(page, 'Go')).toBeEnabled();
});

test('a waypoint can say where the robot is', async ({ page }, testInfo) => {
  await saveMap(page, 'house');
  await button(page, 'Load house').click();
  await button(page, 'Yes, load it').click();
  await button(page, 'Wrong place?').click();
  await button(page, 'Home').click();
  await page.screenshot({ path: testInfo.outputPath('at-waypoint.png') });
  await button(page, 'The robot is here').click();
  await expect(page.getByText(/^Check that the lidar points/)).toBeVisible();
  await expect(position(page)).toHaveText(/^-?0\.0, -?0\.0 m/);
});
