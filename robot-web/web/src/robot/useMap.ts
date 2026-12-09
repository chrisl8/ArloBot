import { useEffect } from 'react';
import {
  gridMapSchema,
  lidarScanSchema,
  type GridMap,
  type LidarScan,
} from '@robot-web/shared';
import { create } from 'zustand';
import { socket } from './useRobot';

/** Both are null while unknown. */
interface MapStore {
  map: GridMap | null;
  scan: LidarScan | null;
}

const nothing: MapStore = { map: null, scan: null };

export const useMap = create<MapStore>(() => nothing);

socket.on('map', (raw) => {
  useMap.setState({ map: gridMapSchema.nullable().catch(null).parse(raw) });
});
socket.on('scan', (raw) => {
  useMap.setState({ scan: lidarScanSchema.nullable().catch(null).parse(raw) });
});
socket.on('disconnect', () => useMap.setState(nothing));

/** Use this on a screen that shows the map. The server only sends it to those. */
export function useWatchMap(): void {
  useEffect(() => {
    const watch = () => socket.emit('watchMap', true);
    if (socket.connected) {
      watch();
    }
    socket.on('connect', watch);
    return () => {
      socket.off('connect', watch);
      if (socket.connected) {
        socket.emit('watchMap', false);
      }
      useMap.setState(nothing);
    };
  }, []);
}
