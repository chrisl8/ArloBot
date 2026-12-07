const isValidName = require('../isValidName');

describe('isValidName', () => {
  it('should accept simple names', () => {
    ['kitchen', 'Map_2', 'first-floor', '1'].forEach((name) => {
      expect(isValidName(name)).toBe(true);
    });
  });

  it('should reject anything unsafe in a path or a shell command', () => {
    [
      '',
      'two words',
      'x; touch /tmp/y',
      '$(reboot)',
      '../escape',
      'a/b',
      '-option',
      'line\n',
      undefined,
      null,
      42,
      ['kitchen'],
    ].forEach((name) => {
      expect(isValidName(name)).toBe(false);
    });
  });
});
