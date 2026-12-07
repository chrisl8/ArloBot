// This code places 'semaphore' files into the file system
// that the ROS Python code and other node apps
// watch and respond to.
// This is called by the Poll tree function,
// so if index.js or the Behavior Tree hang up, this won't happen,
// but then the robot won't be good for much at that point anyway.
// I'm just pointing out that this doesn't actively monitor anything,
// it is called in a polling loop by index.js
const chokidar = require('chokidar');
const fs = require('fs');
const { promisify } = require('util');

const access = promisify(fs.access);
const chmod = promisify(fs.chmod);
const { mkdirp } = require('mkdirp');
const webModelFunctions = require('./webModelFunctions');
const webModel = require('./webModel');
const robotModel = require('./robotModel');
const rosInterface = require('./rosInterface');

const personalDataFolder = `${process.env.HOME}/.arlobot/`;
const statusFolder = `${personalDataFolder}status/`;
const quietFile = `${statusFolder}bequiet`;
const stopFile = `${statusFolder}STOP`;
const checkUsbRelayBankFile = `${statusFolder}checkUsbRelayBank`;
// Note this will only work if we do not KNOW what map we are on.
const foldersExist = {
  statusFolder: false,
};

function getFileNameFromFullPath(path) {
  const splitName = path.split('/');
  return splitName[splitName.length - 1];
}

async function folderExists(folderName) {
  while (!foldersExist[folderName]) {
    try {
      // eslint-disable-next-line no-await-in-loop
      await access(folderName);
      // eslint-disable-next-line no-await-in-loop
      await chmod(folderName, 0o777);
      foldersExist[folderName] = true;
    } catch (e) {
      if (e.errno && e.errno === -2) {
        // eslint-disable-next-line no-await-in-loop
        await mkdirp(folderName, 0o777);
        console.log(`Created status folder ${folderName}`);
      } else {
        console.error(`Error accessing semaphore folder ${folderName}:`);
        console.error(e);
      }
    }
  }
}

// Ensure the status folder exists
folderExists(statusFolder);

const setFileValue = async (path, action) => {
  const fileName = getFileNameFromFullPath(path);
  let deleteFile = false;
  if (fileName === 'STOP') {
    // This event can arrive late, after the file has changed again,
    // and a late 'unlink' must never release a newer stop, so look at the file itself.
    const stopFileExists = fs.existsSync(stopFile);
    if (stopFileExists !== webModel.haltRobot) {
      webModelFunctions.update('haltRobot', stopFileExists);
      rosInterface.setEmergencyStop(stopFileExists);
    }
  } else if (fileName === 'bequiet') {
    webModelFunctions.update('beQuiet', action === 'add');
  } else if (fileName === 'checkUsbRelayBank') {
    webModelFunctions.update('checkUsbRelayBank', true);
    deleteFile = true;
  }
  if (deleteFile) {
    fs.unlink(path, (err) => {
      if (err && err.code !== 'ENOENT') console.error(err);
      if (webModel.debugging && webModel.logOtherMessages) {
        console.log(`successfully deleted ${path}`);
      }
    });
  }
};

// Use chokidar to watch files rather than polling for changes
function startSemaphoreFileWatcher() {
  webModelFunctions.update('semaphoreFilesRead', true);

  robotModel.semaphoreFilesWatcher = chokidar.watch(statusFolder, {
    persistent: true,
  });

  robotModel.semaphoreFilesWatcher
    .on('add', (path) => setFileValue(path, 'add'))
    .on('unlink', (path) => setFileValue(path, 'unlink'));
}

const setSemaphoreFiles = async (text) => {
  if (text === 'talk') {
    webModelFunctions.update('beQuiet', false);
    fs.unlink(quietFile, (err) => {
      if (err && err.code !== 'ENOENT') console.error(err);
      if (webModel.debugging && webModel.logOtherMessages) {
        console.log(`successfully deleted beQuiet file`);
      }
    });
  } else if (text === 'beQuiet') {
    webModelFunctions.update('beQuiet', true);
    fs.writeFile(quietFile, 'quiet\n', (err) => {
      if (err) {
        console.error('Error writing beQuiet file:');
        console.error(err);
        foldersExist[statusFolder] = false;
      }
    });
  } else if (text === 'go') {
    // The stop file is handled synchronously so that a quick stop/go/stop can't end up out of order.
    try {
      fs.rmSync(stopFile, { force: true });
    } catch (e) {
      console.error('Error deleting haltRobot file:');
      console.error(e);
    }
    webModelFunctions.update('haltRobot', false);
    rosInterface.setEmergencyStop(false);
  } else if (text === 'stop') {
    // Stop the robot first. The file is only so that it stays stopped if ROS restarts.
    webModelFunctions.update('haltRobot', true);
    rosInterface.setEmergencyStop(true);
    try {
      fs.writeFileSync(stopFile, 'STOP\n');
    } catch (e) {
      console.error('Error writing haltRobot file:');
      console.error(e);
      foldersExist[statusFolder] = false;
    }
  } else if (text === 'checkUsbRelayBankFile') {
    fs.writeFile(checkUsbRelayBankFile, text, (err) => {
      if (err) {
        console.error(`Error writing ${text} file:`);
        console.error(err);
        foldersExist[statusFolder] = false;
      }
    });
  }
};

exports.setSemaphoreFiles = setSemaphoreFiles;
exports.startSemaphoreFileWatcher = startSemaphoreFileWatcher;
