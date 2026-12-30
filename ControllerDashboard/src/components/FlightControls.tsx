// FlightControls.tsx – polished ARM/DISARM with better layout
import { type FC, useState, useCallback } from 'react';
import { ShieldCheck, ShieldOff, AlertTriangle, Info } from 'lucide-react';
import type { FlightStatus, TelemetryData } from '../types/drone';
import type { WsStatus } from '../services/websocketService';

interface Props {
  flightStatus:   FlightStatus;
  wsStatus:       WsStatus;
  telemetry:      TelemetryData | null;
  throttleValue:  number;
  isSimulation:   boolean;
  onArm:          () => void;
  onDisarm:       () => void;
  lastAckMessage: string;
}

type ConfirmState = 'idle' | 'confirm-arm';

const FlightControls: FC<Props> = ({
  flightStatus, wsStatus, telemetry, throttleValue,
  isSimulation, onArm, onDisarm, lastAckMessage,
}) => {
  const [confirmState, setConfirmState] = useState<ConfirmState>('idle');

  const isConnected   = wsStatus === 'connected';
  const throttleIsZero = throttleValue < 0.02;
  const imuReady      = telemetry?.imu_ready ?? false;
  const isDisarmed    = flightStatus === 'DISARMED';
  const isArming      = flightStatus === 'ARMING';
  const canArm = isConnected && throttleIsZero && imuReady && isDisarmed;

  const armBlockReason = (() => {
    if (!isConnected)    return 'WebSocket not connected';
    if (!throttleIsZero) return 'Lower throttle to zero';
    if (!imuReady)       return 'IMU not ready';
    if (!isDisarmed)     return isArming ? 'Arming in progress…' : 'Already armed';
    return null;
  })();

  const handleArmClick    = useCallback(() => { if (canArm) setConfirmState('confirm-arm'); }, [canArm]);
  const handleDisarmClick = useCallback(() => { onDisarm(); }, [onDisarm]);
  const handleConfirm     = useCallback(() => {
    if (confirmState === 'confirm-arm') onArm();
    setConfirmState('idle');
  }, [confirmState, onArm]);
  const handleCancel = useCallback(() => setConfirmState('idle'), []);

  return (
    <div className="flight-controls">
      {/* Confirm overlay */}
      {confirmState !== 'idle' && (
        <div className="confirm-overlay">
          <div className="confirm-dialog">
            <AlertTriangle size={28} className="confirm-icon" />
            <p className="confirm-text">
              ⚠ Confirm ARM? Motors will spin. Clear the area and remove your hands.
            </p>
            <div className="confirm-buttons">
              <button className="btn btn--danger" onClick={handleConfirm}>Confirm</button>
              <button className="btn btn--secondary" onClick={handleCancel}>Cancel</button>
            </div>
          </div>
        </div>
      )}

      {/* Mode row */}
      <div className="flight-mode-row">
        <span className="mode-label">MODE</span>
        <span className="mode-value">{telemetry?.flight_mode ?? '---'}</span>
        <span className="mode-unavail">
          {telemetry?.flight_mode === 'PREVIEW' ? 'PWM disabled' : telemetry?.flight_mode === 'ANGLE' ? 'Motors enabled' : 'Awaiting telemetry'}
        </span>
      </div>

      {/* ARM / DISARM */}
      <div className="arm-row">
        <button
          className="btn btn--arm"
          onClick={handleArmClick}
          disabled={!canArm || isArming}
          title={armBlockReason ?? 'ARM the drone'}
          aria-label="ARM"
        >
          <ShieldCheck size={16} />
          {isArming ? 'ARMING…' : 'ARM'}
        </button>

        <button
          className="btn btn--disarm"
          onClick={handleDisarmClick}
          disabled={!isConnected}
          title="Emergency DISARM (one tap)"
          aria-label="DISARM"
        >
          <ShieldOff size={16} />
          DISARM
        </button>
      </div>

      {/* Block reason */}
      {armBlockReason && isDisarmed && (
        <p className="arm-block-reason">
          <AlertTriangle size={11} /> {armBlockReason}
        </p>
      )}

      {/* Last ack */}
      {lastAckMessage && (
        <p className="ack-message"><Info size={10} style={{display:'inline',marginRight:4}} />{lastAckMessage}</p>
      )}

      {isSimulation && (
        <p className="sim-notice">SIMULATION — no real hardware commands sent</p>
      )}
    </div>
  );
};

export default FlightControls;
