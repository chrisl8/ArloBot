/*
 * This is a bit of a catchall.
 * Certainly some things here could be broken out into their own behavior files.
 * These are just things to do on every loop.
 */
const webModel = require('../webModel');
const webModelFunctions = require('../webModelFunctions');
const personalData = require('../personalData');
const robotModel = require('../robotModel');
const speechEngine = require('../speechEngine');
const getCmdVelIdleTime = require('../getCmdVelIdleTime');

const publishRobotURL = require('../publishRobotURL');

let intervalCount = 0; // Use this to throttle or space out polling items.
const intervalTop = 10; // Seconds

async function polling() {
  // Argument options: tick
  intervalCount++;
  if (intervalCount > intervalTop) {
    intervalCount = 0;
  }
  if (webModel.debugging && webModel.logBehaviorMessages) {
    const message = ' - Polling';
    console.log(message);
    webModelFunctions.scrollingStatusUpdate(message);
  }
  /* Some things just need to be polled, there is no way around it. Put those here.
   This only repeats about once per second, so it is a pretty good spacing, even without fancy code to slow things down
   but if you want to slow it down, set it to only happen when interval === some number
   below intervalTop.
   Or use some division to hit every odd/even number or multiple of 3.
   */

  speechEngine();

  if (intervalCount === 5) {
    // seconds
    // noinspection ES6MissingAwait
    publishRobotURL.updateRobotURL();
  }
  if (webModel.checkUsbRelayBank) {
    webModelFunctions.update('checkUsbRelayBank', false);
    robotModel.usbRelay.updateAllRelayState();
  }

  // Idle timer to shut off robot when left unattended
  // NOTE: The handlePowerWithoutROS behavior deals with power when ROS isn't running.
  if (
    webModel.ROSisRunning &&
    webModel.idleTimeout &&
    personalData.idleTimeoutInMinutes > 0 &&
    getCmdVelIdleTime() > personalData.idleTimeoutInMinutes
  ) {
    console.log('ROS Idle shutdown.');
    webModelFunctions.scrollingStatusUpdate('ROS Idle shutdown.');
    webModelFunctions.update('shutdownRequested', true);
  }

  // After 2 hours turn on the idle timer again.
  const dateNow = new Date();
  const lastActionDate = new Date(webModel.lastUpdateTime);
  const idleMinutes = (dateNow - lastActionDate) / 1000 / 60;
  if (idleMinutes > 120) {
    if (webModel.debugging && webModel.logBehaviorMessages) {
      console.log(
        `   - Enabling Idle Timeout again after 2 hours of inactivity.`,
      );
    }
    webModelFunctions.update('idleTimeout', true);
  }

  // This behavior is idle, allow behave loop to continue to next entry.
  return true;
}

module.exports = polling;
