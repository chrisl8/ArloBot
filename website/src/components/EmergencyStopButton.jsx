import React from 'react';
import './EmergencyStopButton.css';

const EmergencyStopButton = (props) => {
  // Only offer Resume once the robot itself says that it is stopped.
  // If ROS is not running then nothing can move it, so the request is enough.
  const isStopped =
    props.haltConfirmed === true || (props.haltRobot && !props.ROSisRunning);
  const btnClass = isStopped
    ? 'btn btn-success btn-tight'
    : 'btn btn-danger btn-tight';
  const btnText = isStopped ? 'Resume' : 'Emergency STOP';
  const signal = isStopped ? 'unHaltRobot' : 'haltRobot';

  let warning = '';
  if (!isStopped && props.haltRobot) {
    warning = 'STOP NOT CONFIRMED';
  } else if (props.ROSisRunning && typeof props.haltConfirmed !== 'boolean') {
    warning = 'STOP may not work: no response from robot';
  }

  return (
    <span className="emergency-button">
      {warning && <strong className="text-danger">{warning}&nbsp;</strong>}
      <button
        type="button"
        className={btnClass}
        onClick={() => props.sendDataToRobot(signal)}
      >
        {btnText}
      </button>
    </span>
  );
};

export default EmergencyStopButton;
