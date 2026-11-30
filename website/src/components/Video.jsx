import React from 'react';
import { Collapse, Card, CardBody, CardHeader, CardTitle } from 'reactstrap';
import boolToOnOff from '../utils/boolToOnOff';

const Video = (props) => {
  let cardTitle = 'Video - Camera Off';
  if (props.cameraOn) {
    cardTitle = (
      <span>
        Video&nbsp;-&nbsp;<strong>Camera ON</strong>
      </span>
    );
  }

  let cameraClass = 'btn btn-light';
  let cameraBadgeClass = 'badge rounded-pill bg-secondary';
  if (props.cameraOn) {
    cameraClass = 'btn btn-success';
    cameraBadgeClass = 'badge rounded-pill bg-dark';
  }

  const { videoSource } = props;

  return (
    <Card id="video-card" className="card-title">
      <CardHeader onClick={() => props.toggle('video')}>
        <CardTitle>{cardTitle}</CardTitle>
      </CardHeader>
      <Collapse id="video-card-body" isOpen={props.isOpen}>
        <CardBody>
          {props.personalData.camera0 && (
            <button
              id="cameraButton"
              type="button"
              className={cameraClass}
              onClick={() => props.sendDataToRobot('toggleCamera')}
            >
              Camera&nbsp;
              <span className={cameraBadgeClass}>
                {boolToOnOff(props.cameraOn)}
              </span>
            </button>
          )}
          <img
            id="videoFeed"
            alt="Video feed"
            src={videoSource}
            style={{ width: '100%' }}
          />
        </CardBody>
      </Collapse>
    </Card>
  );
};

export default Video;
