import { expect, it } from 'vitest';
import { compose, inverse, normalizeAngle } from './index.ts';

it('compose turns and moves', () => {
  const result = compose(
    { x: 1, y: 2, heading: Math.PI / 2 },
    { x: 3, y: 0, heading: 0.1 },
  );
  expect(result.x).toBeCloseTo(1);
  expect(result.y).toBeCloseTo(5);
  expect(result.heading).toBeCloseTo(Math.PI / 2 + 0.1);
});

it('inverse undoes a pose', () => {
  const pose = { x: 1.2, y: -0.7, heading: 2.5 };
  const result = compose(inverse(pose), pose);
  expect(result.x).toBeCloseTo(0);
  expect(result.y).toBeCloseTo(0);
  expect(result.heading).toBeCloseTo(0);
});

it('normalizeAngle goes the short way around', () => {
  expect(normalizeAngle(1.5 * Math.PI)).toBeCloseTo(-Math.PI / 2);
});
