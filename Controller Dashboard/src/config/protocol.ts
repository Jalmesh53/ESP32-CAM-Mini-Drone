// ============================================================
// protocol.ts – centralised message factories & validators
// ============================================================
import type {
  ControlMessage,
  ArmRequestMessage,
  DisarmRequestMessage,
  HeartbeatMessage,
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
  yaw:      r3(clamp(values.yaw,     -1, 1)),
  pitch:    r3(clamp(values.pitch,   -1, 1)),
  roll:     r3(clamp(values.roll,    -1, 1)),
});

export const buildArmRequest   = (): ArmRequestMessage    => ({ type: 'arm_request' });
export const buildDisarmRequest = (): DisarmRequestMessage => ({ type: 'disarm_request' });
export const buildHeartbeat    = (): HeartbeatMessage      => ({ type: 'heartbeat' });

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
