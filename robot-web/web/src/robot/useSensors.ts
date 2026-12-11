import { useEffect } from 'react';
import { sensorReportSchema, type SensorReport } from '@robot-web/shared';
import { create } from 'zustand';
import { addSnapshot, type Snapshot } from './sensorView';
import { request, socket, useRobot } from './useRobot';

interface SensorStore {
  /** Null until the server sends one. */
  report: SensorReport | null;
  /** Kept since the screen opened, for HISTORY_MS. */
  history: Snapshot[];
  /** When each button was last seen pressed, by Date.now(). */
  lastPressed: (number | null)[];
  /** The LED whose command waits for its reply. */
  pendingLed: number | null;
  problem: string | null;
}

const empty = {
  report: null,
  history: [],
  lastPressed: [],
  pendingLed: null,
  problem: null,
};

export const useSensors = create<SensorStore>(() => empty);

socket.on('sensors', (raw) => {
  const report = sensorReportSchema.nullable().catch(null).parse(raw);
  useSensors.setState(({ report: before, history, lastPressed }) => {
    if (!report) {
      return { report };
    }
    const now = Date.now();
    const pressedBefore = before?.presses ?? [];
    const status = useRobot.getState().state?.status;
    return {
      report,
      history: report.readings
        ? addSnapshot(history, {
            time: now,
            readings: report.readings,
            heading: status?.heading ?? null,
            gyroHeading: status?.gyro_heading ?? null,
          })
        : history,
      lastPressed: report.presses.map((count, button) =>
        count > (pressedBefore[button] ?? count)
          ? now
          : (lastPressed[button] ?? null),
      ),
    };
  });
});
socket.on('disconnect', () => useSensors.setState({ report: null }));

/** Use this on a screen that shows the sensors. The server only sends them to those. */
export function useWatchSensors(): void {
  useEffect(() => {
    const watch = () => socket.emit('watchSensors', true);
    if (socket.connected) {
      watch();
    }
    socket.on('connect', watch);
    return () => {
      socket.off('connect', watch);
      if (socket.connected) {
        socket.emit('watchSensors', false);
      }
      useSensors.setState(empty);
    };
  }, []);
}

export async function setLed(led: number, on: boolean): Promise<void> {
  if (!socket.connected || useSensors.getState().pendingLed !== null) {
    return;
  }
  useSensors.setState({ pendingLed: led, problem: null });
  const reply = await request({ type: 'setLed', led, on });
  useSensors.setState({
    pendingLed: null,
    problem: reply.ok ? null : reply.reason,
  });
}
