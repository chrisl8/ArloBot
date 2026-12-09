import { useEffect } from 'react';
import {
  gridMapSchema,
  lidarScanSchema,
  pathSchema,
  savedMapSchema,
  type GridMap,
  type LidarScan,
  type Path,
  type SavedMap,
} from '@robot-web/shared';
import { create } from 'zustand';
import { request, socket, type MapCommand } from './useRobot';

/** All of these are null while unknown. */
interface MapData {
  map: GridMap | null;
  scan: LidarScan | null;
  path: Path | null;
}

interface MapStore extends MapData {
  /** The saved maps. Null until the server sends them. */
  maps: SavedMap[] | null;
  pending: boolean;
  /** What went wrong with the last command. */
  problem: string | null;
}

const nothing: MapData = { map: null, scan: null, path: null };

export const useMap = create<MapStore>(() => ({
  ...nothing,
  maps: null,
  pending: false,
  problem: null,
}));

socket.on('map', (raw) => {
  useMap.setState({ map: gridMapSchema.nullable().catch(null).parse(raw) });
});
socket.on('scan', (raw) => {
  useMap.setState({ scan: lidarScanSchema.nullable().catch(null).parse(raw) });
});
socket.on('path', (raw) => {
  useMap.setState({ path: pathSchema.nullable().catch(null).parse(raw) });
});
socket.on('maps', (raw) => {
  useMap.setState({
    maps: savedMapSchema.array().nullable().catch(null).parse(raw),
  });
});
socket.on('disconnect', () => useMap.setState({ ...nothing, maps: null }));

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

/** The reply only says that it was accepted. The state shows how it is going. */
export async function sendMapCommand(command: MapCommand): Promise<boolean> {
  // Socket.io would keep this and send it on reconnecting, when it may no longer be wanted.
  if (!socket.connected) {
    return false;
  }
  // Cancel must not wait for the reply to another command.
  if (command.type !== 'cancelNavigation' && useMap.getState().pending) {
    return false;
  }
  useMap.setState({ pending: true, problem: null });
  const reply = await request(command);
  useMap.setState({
    pending: false,
    problem: (reply.ok ? reply.warning : reply.reason) ?? null,
  });
  return reply.ok;
}
