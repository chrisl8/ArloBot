// The part of personalData that is safe to send to a web browser.
// Only simple top level settings that exist in the template are included,
// so the pushover tokens, the cloud server password,
// and anything left over in an old personal settings file stay on the robot.
const template = require('../scripts/dotarlobot/personalDataForBehavior.json');

module.exports = (personalData) => {
  const publicData = {
    cloudServer: {
      exists: Boolean(
        personalData.cloudServer && personalData.cloudServer.exists,
      ),
    },
  };
  Object.keys(template).forEach((key) => {
    if (
      !key.startsWith('_') &&
      typeof template[key] !== 'object' &&
      typeof personalData[key] !== 'object' &&
      personalData[key] !== undefined
    ) {
      publicData[key] = personalData[key];
    }
  });
  return publicData;
};
