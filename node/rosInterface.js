const fs = require('fs');
const ROSLIB = require('roslib');
const personalData = require('./personalData');
const webModel = require('./webModel');
const webModelFunctions = require('./webModelFunctions');
const tts = require('./tts');
const robotModel = require('./robotModel');
// Set last movement to now to initiate the idle timer
robotModel.lastMovementTime = Date.now();

const stopFile = `${process.env.HOME}/.arlobot/status/STOP`;

// Copied from arloweb.js
/** @namespace personalData.rosLibDelay */
let ros; // Empty global for actual connection.
const longDelay = personalData.rosLibDelay * 1000;

// Define a list of ROS Parameters to monitor
// NOTE: Add an instance to webModel if you want this sent to the web app!
// ROS 2 parameters belong to a node, and rosapi wants them as '<node_name>:<param_name>'.
// These are declared by propeller_node, which runs as the node '/arlobot'
// and re-reads them every loop, sending changes to the Propeller board.
const rosParameters = {
  ignoreCliffSensors: {
    param: webModel.rosParameters.ignoreCliffSensors,
    label: 'ignoreCliffSensors',
    path: '/arlobot:ignoreCliffSensors',
  },
  ignoreProximity: {
    param: webModel.rosParameters.ignoreProximity,
    label: 'ignoreProximity',
    path: '/arlobot:ignoreProximity',
  },
  ignoreIRSensors: {
    param: webModel.rosParameters.ignoreIRSensors,
    label: 'ignoreIRSensors',
    path: '/arlobot:ignoreIRSensors',
  },
  ignoreFloorSensors: {
    param: webModel.rosParameters.ignoreFloorSensors,
    label: 'ignoreFloorSensors',
    path: '/arlobot:ignoreFloorSensors',
  },
  // mapName is not here: no ROS 2 node has a mapname parameter.
  // setParam('mapName') still updates webModel, which is all loadMap.js uses it for.
};

function closeDeadROSConnection() {
  // TODO: Does this ever happen?
  console.log('Closing dead ROS connection.');
  if (ros !== undefined) {
    ros.close();
  }
  console.log('CLOSED dead ROS connection!');
}

function callEmergencyStopService(stop) {
  const service = new ROSLIB.Service({
    ros,
    name: '/emergency_stop', // Provided by propeller_node
    serviceType: 'std_srvs/srv/SetBool',
  });
  service.callService(
    new ROSLIB.ServiceRequest({ data: stop }),
    (result) => webModelFunctions.scrollingStatusUpdate(result.message),
    (error) => {
      const message = `Emergency stop ${stop ? 'request' : 'release'} FAILED: ${error}`;
      console.error(message);
      webModelFunctions.scrollingStatusUpdate(message);
    },
  );
}

// Otherwise the robot would carry on to its old destination when the stop is released.
function cancelNavigation(callback) {
  const service = new ROSLIB.Service({
    ros,
    name: '/navigate_to_pose/_action/cancel_goal',
    serviceType: 'action_msgs/srv/CancelGoal',
  });
  // An all zero goal ID and time stamp means "cancel every goal".
  service.callService(
    new ROSLIB.ServiceRequest({
      goal_info: {
        goal_id: { uuid: new Array(16).fill(0) },
        stamp: { sec: 0, nanosec: 0 },
      },
    }),
    () => callback(true),
    (error) => {
      console.error(`Unable to cancel navigation: ${error}`);
      callback(false);
    },
  );
}

function setEmergencyStop(stop) {
  if (!ros || !ros.isConnected) {
    // propeller_node checks the STOP file when it starts,
    // and watchEmergencyStop() repeats the stop request if that isn't enough.
    return;
  }
  if (stop) {
    callEmergencyStopService(true);
    cancelNavigation(() => {});
    return;
  }
  // A goal may have been set while the robot was stopped, so cancel again before releasing.
  // If there is no answer, for example because Nav2 is not running, release anyway.
  let released = false;
  const release = () => {
    if (!released) {
      released = true;
      // Stop may have been pressed again while waiting, here or in robot-web,
      // which shares the file. We may not have noticed the file yet, so look at it.
      if (!webModel.haltRobot && !fs.existsSync(stopFile)) {
        callEmergencyStopService(false);
      }
    }
  };
  cancelNavigation(release);
  setTimeout(release, 2000);
}

function watchEmergencyStop() {
  let staleTimer;
  const emergencyStopActive = new ROSLIB.Topic({
    ros,
    name: '/emergency_stop_active', // propeller_node repeats this every second
    messageType: 'std_msgs/msg/Bool',
  });
  emergencyStopActive.subscribe((message) => {
    clearTimeout(staleTimer);
    staleTimer = setTimeout(() => {
      webModelFunctions.update('haltConfirmed', null);
    }, 4000);
    webModelFunctions.update('haltConfirmed', message.data);
    // Only ever repeat a stop from here, never a release.
    if (webModel.haltRobot && !message.data) {
      setEmergencyStop(true);
    }
  });
}

function subscribeToActiveStatus() {
  // Remember to add new instances to talkToROS() at the end!
  // This should serve as a template for all topic subscriptions
  // Make sure we are still connected.

  // Make sure service exists:
  const closeDeadConnectionTime = setTimeout(closeDeadROSConnection, longDelay);
  ros.getTopics(() => {
    // Arguments: result // Unfortunately this can stall with no output!
    clearTimeout(closeDeadConnectionTime);

    // THIS is where you put the subscription code:
    const cmdActiveStatus = new ROSLIB.Topic({
      ros,
      name: '/cmd_vel', // Obtain name by running 'rostopic list'
      messageType: 'geometry_msgs/Twist', // Obtain Type by running 'rostopic info <name>'
    }); // Obtain message.??? by running 'rosmsg show <messageType>'
    cmdActiveStatus.subscribe((message) => {
      if (webModel.debugging && webModel.logOtherMessages) {
        console.log(`Command Velocity Topic says:`);
        console.log(message.data);
      }
      robotModel.lastMovementTime = Date.now();
    });

    // THIS is where you put the subscription code:
    const arlobotArloStatus = new ROSLIB.Topic({
      ros,
      name: '/arlo_status', // Obtain name by running 'rostopic list'
      messageType: 'arlobot_interfaces/msg/ArloStatus', // Obtain Type by running 'rostopic info <name>'
    }); // Obtain message.??? by running 'rosmsg show <messageType>'
    arlobotArloStatus.subscribe((message) => {
      for (const key in message) {
        if (message.hasOwnProperty(key)) {
          webModelFunctions.updateRosTopicItem(key, message[key]);
        }
      }
    });

    // THIS is where you put the subscription code:
    const arlobotJoystick = new ROSLIB.Topic({
      ros,
      name: '/joy', // Obtain name by running 'rostopic list'
      messageType: 'sensor_msgs/Joy', // Obtain Type by running 'rostopic info <name>'
    }); // Obtain message.??? by running 'rosmsg show <messageType>'
    let readyToTalkAgain = true;
    arlobotJoystick.subscribe((message) => {
      // console.log(message.buttons);
      // A, B, X, Y, LB, RB, BACK, START, Xbox360, LeftStick, RightStick, Left, Right, Up, Down
      if (readyToTalkAgain) {
        let spoke = false;
        if (message.buttons[0] === 1) {
          // noinspection JSIgnoredPromiseFromCall
          tts('Hello, my name is two flower');
          spoke = true;
        } else if (message.buttons[1] === 1) {
          // noinspection JSIgnoredPromiseFromCall
          tts('What is your name?');
          spoke = true;
        } else if (message.buttons[3] === 1) {
          // noinspection JSIgnoredPromiseFromCall
          tts('Nice to meet you.');
          spoke = true;
        } else if (message.buttons[2] === 1) {
          // noinspection JSIgnoredPromiseFromCall
          tts('Excuse me.');
          spoke = true;
        } else if (message.buttons[5] === 1) {
          // noinspection JSIgnoredPromiseFromCall
          tts('~/.arlobot/sounds/readyMaster.wav');
          spoke = true;
        } else if (message.buttons[11] === 1) {
          // noinspection JSIgnoredPromiseFromCall
          tts('~/.arlobot/sounds/Exterminate.wav');
          spoke = true;
        } else if (message.buttons[12] === 1) {
          // noinspection JSIgnoredPromiseFromCall
          tts('~/.arlobot/sounds/input1.wav');
          spoke = true;
        } else if (message.buttons[13] === 1) {
          // noinspection JSIgnoredPromiseFromCall
          tts('~/.arlobot/sounds/affirmative.wav');
          spoke = true;
        } else if (message.buttons[14] === 1) {
          // noinspection JSIgnoredPromiseFromCall
          tts('~/.arlobot/sounds/depressed.wav');
          spoke = true;
        }
        if (spoke) {
          // The joy node sets a repeat on the output
          // of joystick inputs to ensure that movement continues.
          // ROS only keeps the robot moving if twist commands keep coming in,
          // but this causes problems for buttons doing other things,
          // hence a cool down.
          readyToTalkAgain = false;
          setTimeout(() => {
            readyToTalkAgain = true;
          }, 1000);
        }
      }
      /*
       for (let key in message) {
       if (message.hasOwnProperty(key)) {
       webModelFunctions.updateRosTopicItem(key, message[key]);
       }
       }
       */
    });

    // TODO:
    //    2. Actions based on having set a goal, like talk, noises, lights, etc.
    // THIS is where you put the subscription code:
    const moveBaseCurrentGoal = new ROSLIB.Topic({
      ros,
      // Nav2 replaced move_base. bt_navigator takes goals from /goal_pose (RViz's "Nav2 Goal" tool publishes there).
      // Goals sent straight to the navigate_to_pose action do not show up here.
      name: '/goal_pose', // Obtain name by running 'ros2 topic list'
      messageType: 'geometry_msgs/PoseStamped', // Obtain Type by running 'rostopic info <name>'
    }); // Obtain message.??? by running 'rosmsg show <messageType>'
    moveBaseCurrentGoal.subscribe((message) => {
      robotModel.lastGoalPose = `pose: { position: { x: ${message.pose.position.x}, y: ${message.pose.position.y}, z: ${message.pose.position.z} }, orientation: { x: ${message.pose.orientation.x}, y: ${message.pose.orientation.y}, z: ${message.pose.orientation.z}, w: ${message.pose.orientation.w}} }`;
      webModelFunctions.updateRosTopicItem('goalStatus', 'New Goal Set.');
    });

    // TODO:
    //    2. Respond to reaching or failing goals with thing slike talking or lights or something.
    // Nav2 reports goal results through the navigate_to_pose action's status topic.
    // Each message lists recent goals; the last one is the newest.
    // Status codes are from action_msgs/msg/GoalStatus.
    const goalStatusText = {
      0: 'Goal status unknown.',
      1: 'Goal accepted.',
      2: 'Navigating to goal.',
      3: 'Canceling goal.',
      4: 'Goal reached.',
      5: 'Goal canceled.',
      6: 'Goal aborted.',
    };
    let lastGoalStatus;
    const moveBaseResult = new ROSLIB.Topic({
      ros,
      name: '/navigate_to_pose/_action/status', // Obtain name by running 'ros2 topic list --include-hidden-topics'
      messageType: 'action_msgs/msg/GoalStatusArray', // Obtain Type by running 'ros2 topic info <name>'
    }); // Obtain message.??? by running 'ros2 interface show <messageType>'
    moveBaseResult.subscribe((message) => {
      if (!message.status_list || message.status_list.length === 0) {
        return;
      }
      const { status } = message.status_list[message.status_list.length - 1];
      if (status === lastGoalStatus) {
        return;
      }
      lastGoalStatus = status;
      const statusText = goalStatusText[status] || `Goal status ${status}.`;
      webModelFunctions.updateRosTopicItem('goalStatus', statusText);
      if (webModel.makeMapRunning && status === 4 && robotModel.lastGoalPose) {
        robotModel.mapMakingGoalList.push(robotModel.lastGoalPose);
        /*
          TODO:
          2. Create a method to replay the list.
         */
      }
    });
  });
}

function pollParams() {
  function checkParameter(prop) {
    rosParameters[prop].param.get((value) => {
      // console.log(rosParameters[prop].label + ': ' + value);
      // Assign state to webModel object for view by web page.
      if (webModel.rosParameters.hasOwnProperty(prop)) {
        webModelFunctions.updateRosParameter(prop, value);
        // webModel.rosParameters[prop] = value;
        // console.log('For web: ' + webModel.rosParameters[prop]);
      }
    });
  }

  for (const prop in rosParameters) {
    if (rosParameters.hasOwnProperty(prop)) {
      checkParameter(prop);
    }
  }

  setTimeout(pollParams, longDelay);
}

function talkToROS() {
  // If you wanted to dump ALL params:
  // ros.getParams(function(params) {
  //    console.log('ROSLIB Params:');
  //    console.log(params);
  // });

  // Start subscriptions:
  // Each topic function will do its own checking to see if the topic is live or not.
  setTimeout(subscribeToActiveStatus, longDelay); // Start with a slight delay

  // Enumerate parameters to watch
  for (const prop in rosParameters) {
    if (rosParameters.hasOwnProperty(prop)) {
      rosParameters[prop].param = new ROSLIB.Param({
        ros,
        name: rosParameters[prop].path,
      });
    }
  }
  // and poll them.
  pollParams();
}

function setParam(paramLabel, value) {
  if (!personalData.demoWebSite) {
    if (rosParameters.hasOwnProperty(paramLabel)) {
      if (rosParameters[paramLabel].param) {
        rosParameters[paramLabel].param.set(value);
      }
    }
  }
  // Fake update for web interface to see until polling picks it up.
  // This also covers the case if this is a demo site.
  webModelFunctions.updateRosParameter(paramLabel, value);
}

// Copied from arloweb.js
// Be sure to set url to point to localhost,
// and change any references to web objects with console.log (i.e. setActionField)
function pollROS() {
  // console.log('ROSLIB pollROS run');

  ros = new ROSLIB.Ros({
    url: 'ws://localhost:9090',
    // This eliminates a warning about utf8:
    encoding: 'ascii',
  });

  ros.on('connection', () => {
    webModelFunctions.scrollingStatusUpdate('ROSLIB Websocket connected.');
    // Set last movement to now to initiate the idle timer
    robotModel.lastMovementTime = Date.now();
    // Tell the system that ROS is up, even if it wasn't started via the script in Node
    webModelFunctions.update('ROSisRunning', true);
    watchEmergencyStop();
    // connectRequested = true;
    // updateConnectedButton();
    // checkROSServices();
    setTimeout(talkToROS, longDelay);
  });

  ros.on('error', () => {
    // Arguments: error
    // console.log('Error connecting to websocket server: ', error);
    // console.log('ROSLIB Websocket error');
    if (ros !== undefined) {
      ros.close();
    }
  });

  ros.on('close', () => {
    // console.log('Connection to ROSLIB Websocket server closed.');
    webModelFunctions.scrollingStatusUpdate('ROSLIB Websocket closed');
    webModelFunctions.update('haltConfirmed', null);
    // ROS may have been stopped somewhere else, such as in robot-web.
    // If it was started here, startROS.js keeps track of it.
    if (!robotModel.RosProcess.started) {
      webModelFunctions.update('ROSisRunning', false);
    }
    // updateConnectedButton();
    setTimeout(pollROS, longDelay);
  });
}

function start() {
  pollROS();
}

exports.start = start;
exports.setParam = setParam;
exports.setEmergencyStop = setEmergencyStop;
