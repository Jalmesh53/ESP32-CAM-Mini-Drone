// ============================================================
// Drone Types – shared across all components, hooks, services
// ============================================================

export type ConnectionStatus = 'connected' | 'connecting' | 'disconnected' | 'error';

export type FlightStatus = 'DISARMED' | 'ARMING' | 'ARMED';

export type FlightMode = 'ANGLE' | 'ACRO' | 'ALT_HOLD' | 'GPS_HOLD' | 'RTH';

export type BatteryStatus = 'Normal' | 'Low' | 'Critical' | 'Unknown';

// ------------------------------------------------------------
// Joystick
// ------------------------------------------------------------
export interface JoystickValues {
  throttle: number;   // 0.0 → 1.0
  yaw: number;        // -1.0 → 1.0
  pitch: number;      // -1.0 → 1.0
  roll: number;       // -1.0 → 1.0
}

// ------------------------------------------------------------
// Telemetry – received from ESP32
// ------------------------------------------------------------
export interface TelemetryData {
  armed: boolean;
  battery_voltage: number | null;
  pitch: number | null;
  roll: number | null;
  yaw: number | null;
  throttle: number | null;
  imu_ready: boolean;
  flight_mode: FlightMode;
  wifi_rssi?: number | null;
  motors?: [number, number, number, number] | null;
  timestamp: number;           // ms since epoch – set on receive
}

// ------------------------------------------------------------
// App-level config (stored / editable via Settings)
// ------------------------------------------------------------
export interface AppConfig {
  espIp: string;
  wsEndpoint: string;
  cameraEndpoint: string;
  controlRateHz: number;
  joystickSensitivity: number;
  expoFactor: number;
  batteryWarnVoltage: number;
  batteryCritVoltage: number;
  simulationMode: boolean;
}

// ------------------------------------------------------------
// WebSocket protocol – outgoing messages
// ------------------------------------------------------------
export interface ControlMessage {
  type: 'control';
  throttle: number;
  yaw: number;
  pitch: number;
  roll: number;
}

export interface ArmRequestMessage {
  type: 'arm_request';
}

export interface DisarmRequestMessage {
  type: 'disarm_request';
}

export interface HeartbeatMessage {
  type: 'heartbeat';
}

export type OutgoingMessage =
  | ControlMessage
  | ArmRequestMessage
  | DisarmRequestMessage
  | HeartbeatMessage;

// ------------------------------------------------------------
// WebSocket protocol – incoming messages
// ------------------------------------------------------------
export interface TelemetryMessage {
  type: 'telemetry';
  armed: boolean;
  battery_voltage: number;
  pitch: number;
  roll: number;
  yaw: number;
  throttle: number;
  imu_ready: boolean;
  flight_mode: FlightMode;
  wifi_rssi?: number | null;
  motors?: [number, number, number, number] | null;
}

export interface AckMessage {
  type: 'ack';
  command: 'arm' | 'disarm';
  success: boolean;
  message: string;
}

export type IncomingMessage = TelemetryMessage | AckMessage;
