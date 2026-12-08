const mockCalls = [];
const mockFiles = { stop: false };
const mockHandlers = {};
let mockAnswerCancel;

jest.mock('roslib', () => ({
  Ros: class {
    isConnected = true;

    on(event, handler) {
      mockHandlers[event] = handler;
    }

    connect() {}

    close() {}
  },
  ServiceRequest: class {
    constructor(request) {
      Object.assign(this, request);
    }
  },
  Service: class {
    constructor({ name }) {
      this.name = name;
    }

    callService(request, callback) {
      if (this.name === '/emergency_stop') {
        mockCalls.push(request.data);
      } else {
        mockAnswerCancel = callback;
      }
    }
  },
}));
jest.mock('fs', () => {
  const fs = jest.requireActual('fs');
  return {
    ...fs,
    existsSync: (path) =>
      String(path).endsWith('/.arlobot/status/STOP')
        ? mockFiles.stop
        : fs.existsSync(path),
  };
});

const robotModel = require('../robotModel');
const webModel = require('../webModel');
const rosInterface = require('../rosInterface');

describe('releasing the emergency stop', () => {
  beforeAll(() => {
    jest.useFakeTimers();
    rosInterface.start();
  });
  afterAll(() => jest.useRealTimers());
  beforeEach(() => {
    mockCalls.length = 0;
    mockFiles.stop = false;
  });

  it('releases the robot once navigation is cancelled', () => {
    rosInterface.setEmergencyStop(false);
    expect(mockCalls).toEqual([]);
    mockAnswerCancel();
    expect(mockCalls).toEqual([false]);
  });

  it('does not undo a STOP that robot-web saved in the meantime', () => {
    rosInterface.setEmergencyStop(false);
    mockFiles.stop = true;
    mockAnswerCancel();
    jest.advanceTimersByTime(3000);
    expect(mockCalls).toEqual([]);
  });
});

describe('when the connection to ROS closes', () => {
  beforeAll(() => {
    jest.useFakeTimers();
    rosInterface.start();
  });
  afterAll(() => jest.useRealTimers());
  beforeEach(() => {
    webModel.ROSisRunning = true;
  });
  afterEach(() => {
    robotModel.RosProcess = {};
  });

  it('knows that ROS stopped if it was started somewhere else', () => {
    mockHandlers.close();
    expect(webModel.ROSisRunning).toBe(false);
  });

  it('leaves it to startROS.js if ROS was started here', () => {
    robotModel.RosProcess = { started: true };
    mockHandlers.close();
    expect(webModel.ROSisRunning).toBe(true);
  });
});
