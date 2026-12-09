import type { GridMap } from '@robot-web/shared';
import { describe, expect, it } from 'vitest';
import { fitMap, moveView, toCanvas, toMap } from './mapGeometry';

const size = { width: 400, height: 300 };
const view = { center: { x: 2, y: 1 }, scale: 50 };
const map: GridMap = {
  width: 200,
  height: 100,
  resolution: 0.05,
  x: -1,
  y: -2,
  cells: new Uint8Array(20_000),
};

describe('map geometry', () => {
  it('puts up on the map at the top of the canvas', () => {
    expect(toCanvas(view, size, { x: 3, y: 2 })).toEqual({ x: 250, y: 100 });
  });

  it('converts both ways', () => {
    const point = toMap(view, size, { x: 37, y: 212 });
    const back = toCanvas(view, size, point);
    expect(back.x).toBeCloseTo(37);
    expect(back.y).toBeCloseTo(212);
  });

  it('shows the whole map', () => {
    const fitted = fitMap(map, size);
    const corner = toCanvas(fitted, size, { x: -1, y: -2 });
    const opposite = toCanvas(fitted, size, { x: 9, y: 3 });
    expect(corner.x).toBeGreaterThanOrEqual(0);
    expect(corner.y).toBeLessThanOrEqual(size.height);
    expect(opposite.x).toBeLessThanOrEqual(size.width);
    expect(opposite.y).toBeGreaterThanOrEqual(0);
  });

  it('keeps what is under the finger under it, also while zooming', () => {
    const from = { x: 100, y: 50 };
    const to = { x: 180, y: 90 };
    const held = toMap(view, size, from);
    for (const zoom of [1, 1.5, 1000]) {
      const moved = toCanvas(moveView(view, size, from, to, zoom), size, held);
      expect(moved.x).toBeCloseTo(to.x);
      expect(moved.y).toBeCloseTo(to.y);
    }
  });
});
