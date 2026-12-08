import { describe, expect, it } from 'vitest';
import { commandReplySchema, commandSchema } from './index.ts';

describe('commandSchema', () => {
  it('accepts the known commands', () => {
    expect(commandSchema.parse({ type: 'stop' })).toEqual({ type: 'stop' });
    expect(commandSchema.parse({ type: 'resume' })).toEqual({ type: 'resume' });
  });

  it.each([
    undefined,
    null,
    'stop',
    {},
    { type: 'go' },
    { type: 'stop', extra: 1 },
  ])('rejects %j', (command) => {
    expect(commandSchema.safeParse(command).success).toBe(false);
  });
});

it('a failed reply must give a reason', () => {
  expect(commandReplySchema.safeParse({ ok: false }).success).toBe(false);
});
