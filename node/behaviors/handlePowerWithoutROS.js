const { execFile } = require('child_process');
const path = require('path');
const personalData = require('../personalData');
const webModel = require('../webModel');
const webModelFunctions = require('../webModelFunctions');
const robotModel = require('../robotModel');
const wait = require('../wait');

const stopRplidarIntervalMs = 5 * 60 * 1000;
let lastRplidarStop = 0;

// The RPLIDAR keeps spinning if rplidar_node dies without stopping it,
// which wears out the motor. ros_kill.sh already stops it on shutdown,
// but check whenever ROS is not running, including right after Node starts,
// in case something else left it on. The script does nothing while
// rplidar_node is running.
function stopRplidarWhenRosIsOff() {
  if (
    !personalData.hasRPLIDAR ||
    webModel.ROSstart ||
    webModel.ROSisRunning ||
    webModel.killRosHasRun ||
    robotModel.RosProcess.started ||
    Date.now() - lastRplidarStop < stopRplidarIntervalMs
  ) {
    return;
  }
  lastRplidarStop = Date.now();
  execFile(
    path.join(__dirname, '..', '..', 'scripts', 'stop_rplidar_motor.sh'),
    (error, stdout, stderr) => {
      // Normal output is skipped to keep the log quiet, as this repeats.
      if (error || stderr) {
        const message = `stop_rplidar_motor.sh failed: ${stderr || error}`;
        console.log(message);
        webModelFunctions.scrollingStatusUpdate(message);
      }
    },
  );
}

async function handleUsbHubPower() {
  if (webModel.debugging && webModel.logBehaviorMessages) {
    const message = ' - Checking: Handle Power without ROS';
    console.log(message);
    webModelFunctions.scrollingStatusUpdate(message);
  }

  stopRplidarWhenRosIsOff();

  // Power off all regular Relays after the idle timeout,
  // whether plugged in or not.
  // NOTE: My last try at running this "continuously" it drained the 12v batteries,
  // even when plugged in. Maybe my batteries are old, but it seems best to NOT do that.
  // Hence, idle power off, even when plugged in.
  // NOTE2: The idle timeout for while ROS is running is handled in polling right now.
  /** @namespace personalData.idleTimeoutInMinutes */
  if (
    !webModel.ROSisRunning &&
    webModel.idleTimeout &&
    personalData.idleTimeoutInMinutes > 0
  ) {
    // NOTE: If you turn on debugging, this will update every behavior loop (1 second)
    const dateNow = new Date();
    const lastActionDate = new Date(webModel.lastUpdateTime);

    const idleMinutes = (dateNow - lastActionDate) / 1000 / 60;
    if (webModel.debugging && webModel.logOtherMessages) {
      console.log(
        `Idle Check: ${dateNow} - ${lastActionDate} = ${idleMinutes}`,
      );
    }
    if (idleMinutes > personalData.idleTimeoutInMinutes) {
      console.log('Idle power down.');
      webModelFunctions.scrollingStatusUpdate('Idle power down.');
      /** @namespace personalData.useUSBrelay */
      if (personalData.useUSBrelay) {
        await wait(1); // The usbRelay calls just made by polling can clobber this if we don't wait.
        robotModel.usbRelay.switchRelay('all', 'off');
      }
      // In theory this is 100% done,
      // but since we did act, make the loop start over
      return false;
    }
  }
  // This behavior is idle, allow behave loop to continue to next entry.
  return true;
}

module.exports = handleUsbHubPower;
