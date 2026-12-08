export interface ServiceReport {
  state: 'stopped' | 'active' | 'stopping' | 'failed';
  /** Different for every start. */
  invocation: string;
  /** The end of its log, only if it failed. */
  log: string[];
}

/** The service that runs ROS on the robot. Nothing here may hang. */
export interface RosService {
  /** Null if there is no such service, or no answer. */
  read(): Promise<ServiceReport | null>;
  /** Resolves once the request is accepted, not when ROS is running. Rejects if it is refused. */
  start(): Promise<void>;
  /** Resolves once the request is accepted, not when ROS has stopped. Rejects if it is refused. */
  stop(): Promise<void>;
  close(): void;
}
