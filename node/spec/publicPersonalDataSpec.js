const publicPersonalData = require('../publicPersonalData');
const template = require('../../scripts/dotarlobot/personalDataForBehavior.json');

describe('publicPersonalData', () => {
  const result = publicPersonalData({
    ...template,
    robotName: 'Testy',
    useUSBrelay: true,
    pushover: { TOKEN: 'secretToken', USER: 'secretUser' },
    cloudServer: { exists: true, password: 'secretPassword' },
    oldSetting: 'secretLeftover',
  });

  it('should include the settings that the website uses', () => {
    expect(result.robotName).toBe('Testy');
    expect(result.useUSBrelay).toBe(true);
    expect(result.hasRPLIDAR).toBe(false);
    expect(result.cloudServer).toEqual({ exists: true });
  });

  it('should not include secrets', () => {
    expect(JSON.stringify(result)).not.toContain('secret');
  });
});
