// Send message via Pushover API, which is free!
const Push = require('pushover-notifications');
const personalData = require('./personalData');

function pushMe(text) {
  if (!personalData.pushover.USER || !personalData.pushover.TOKEN) {
    return;
  }
  const p = new Push({
    user: personalData.pushover.USER,
    token: personalData.pushover.TOKEN,
    // Without onerror the library throws on any API error, which crashes Node
    // (and Node's exit handler then kills ROS).
    onerror: (err) => console.log(`Pushover error: ${err}`),
  });
  const msg = {
    message: text,
    // sound: personalData.pushover.sound,
    // priority: -1,
  };
  p.send(msg);
}

module.exports = pushMe;

if (require.main === module) {
  if (process.argv.length < 3) {
    console.log('You must provide text for the message, like this:');
    console.log(`node pushMe.js "test message"`);
    process.exit();
  }
  pushMe(process.argv[2]);
}
