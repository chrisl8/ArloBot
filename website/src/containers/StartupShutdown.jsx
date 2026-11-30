import React, { Component } from 'react';
import { Collapse, Card, CardBody, CardHeader, CardTitle } from 'reactstrap';

class StartupShutdown extends Component {
  componentDidMount() {
    this.props.handleUpdateStartupElement(this.cardDiv);
  }

  render() {
    let cardTitleText = <span>Startup/Shutdown</span>;
    if (this.props.ROSisRunning) {
      cardTitleText = (
        <span>
          Startup/Shutdown -{' '}
          <span style={{ fontWeight: 'bold' }}>ROS is Running.</span>
        </span>
      );
    } else if (!this.props.ROSisRunning && !this.props.ROSstart) {
      cardTitleText = (
        <span>
          Startup/Shutdown -{' '}
          <span style={{ fontWeight: 'bold' }}>ROS Stopped.</span>
        </span>
      );
    } else if (!this.props.ROSisRunning && this.props.ROSstart) {
      cardTitleText = (
        <span>
          Startup/Shutdown -{' '}
          <span style={{ fontWeight: 'bold' }}>
            Please wait, ROS is starting . . .
          </span>
        </span>
      );
    }

    return (
      <div
        ref={(element) => {
          this.cardDiv = element;
        }}
      >
        <Card id="startup-shutdown-card" className="card-title">
          <CardHeader onClick={() => this.props.toggle('startupShutdown')}>
            <CardTitle>{cardTitleText}</CardTitle>
          </CardHeader>
          <Collapse id="startup-shutdown-card-body" isOpen={this.props.isOpen}>
            <CardBody>
              {!this.props.ROSisRunning && !this.props.ROSstart && (
                <button
                  type="button"
                  className="btn btn-success"
                  onClick={() => this.props.sendDataToRobot('startROS')}
                >
                  Start ROS
                </button>
              )}
              {!this.props.ROSisRunning && this.props.ROSstart && (
                <button type="button" className="btn">
                  Starting...
                </button>
              )}
              {this.props.ROSisRunning && (
                <button
                  type="button"
                  className="btn btn-danger"
                  onClick={() => this.props.sendDataToRobot('stopROS')}
                >
                  Stop ROS
                </button>
              )}
              <button
                type="button"
                className="btn btn-danger"
                onClick={() => this.props.sendDataToRobot('exit')}
              >
                Reset Robot Server
              </button>
            </CardBody>
          </Collapse>
        </Card>
      </div>
    );
  }
}

export default StartupShutdown;
