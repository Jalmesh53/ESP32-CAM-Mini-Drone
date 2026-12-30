// ============================================================
// protocol.ts – centralised message factories & validators
// ============================================================
import type {
  ControlMessage,
  ArmRequestMessage,
  DisarmRequestMessage,
  HeartbeatMessage,
  IncomingMessage,
  JoystickValues,
} from '../types/drone';

/** Clamp a number to [min, max] */
export const clamp = (v: number, min: number, max: number): number =>
  Math.max(min, Math.min(max, v));

/** Round to 3 decimal places – keeps messages compact */
export const r3 = (v: number): number => Math.round(v * 1000) / 1000;

/** Build a validated control message */
export const buildControlMessage = (values: JoystickValues): ControlMessage => ({
  type: 'control',
  throttle: r3(clamp(values.throttle, 0, 1)),
  roll:     r3(clamp(values.roll,    -1, 1)),
  pitch:    r3(clamp(values.pitch,   -1, 1)),
  yaw:      r3(clamp(values.yaw,     -1, 1)),
});

export const buildArmRequest    = (): ArmRequestMessage    => ({ type: 'arm_request' });
export const buildDisarmRequest = (): DisarmRequestMessage => ({ type: 'disarm_request' });
export const buildHeartbeat     = (): HeartbeatMessage     => ({ type: 'heartbeat' });

/** Validate that all numeric fields are in expected range */
export const isValidControlMessage = (msg: ControlMessage): boolean => {
  const { throttle, yaw, pitch, roll } = msg;
  return (
    throttle >= 0 && throttle <= 1 &&
    yaw >= -1 && yaw <= 1 &&
    pitch >= -1 && pitch <= 1 &&
    roll >= -1 && roll <= 1
  );
};

/** Parse and validate an incoming WebSocket JSON frame */
export const parseIncomingMessage = (raw: string): IncomingMessage | null => {
  try {
    const data = JSON.parse(raw) as Record<string, unknown>;
    if (!data || typeof data !== 'object') return null;

    if (data.type === 'telemetry') {
      const motorsRaw = Array.isArray(data.motors) && data.motors.length === 4
        ? (data.motors.map((m) => (typeof m === 'number' ? clamp(m, 0, 100) : 0)) as [number, number, number, number])
        : null;

      return {
        type: 'telemetry',
        armed: Boolean(data.armed),
        imu_ready: Boolean(data.imu_ready),
        flight_mode: typeof data.flight_mode === 'string' ? (data.flight_mode as IncomingMessage['type'] extends 'telemetry' ? never : never) : 'ANGLE',
        reason: typeof data.reason === 'string' ? data.reason : undefined,
        roll: typeof data.roll === 'number' ? data.roll : null,
        pitch: typeof data.pitch === 'number' ? data.pitch : null,
        yaw: typeof data.yaw === 'number' ? data.yaw : null,
        throttle: typeof data.throttle === 'number' ? data.throttle : null,
        motors: motorsRaw,
        battery_voltage: typeof data.battery_voltage === 'number' ? data.battery_voltage : null,
        wifi_rssi: typeof data.wifi_rssi === 'number' ? data.wifi_rssi : null,
      } as IncomingMessage;
    }

    if (data.type === 'ack') {
      return {
        type: 'ack',
        command: typeof data.command === 'string' ? data.command : 'arm',
        success: Boolean(data.success),
        message: typeof data.message === 'string' ? data.message : '',
      };
    }

    return null;
  } catch {
    return null;
  }
};
