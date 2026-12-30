// StatusBar.tsx – Top bar with connection status, battery, flight state, and compact ARM/DISARM
import { type FC, useState, useCallback, useEffect } from 'react';
import { Settings, Wifi, Radio, BatteryMedium, AlertTriangle, ShieldCheck, ShieldOff, Maximize2, Minimize2 } from 'lucide-react';
import ConnectionIndicator from './ConnectionIndicator';
import type { WsStatus } from '../services/websocketService';
import type { FlightStatus, TelemetryData, BatteryStatus, AppConfig } from '../types/drone';

interface Props {
  wsStatus:         WsStatus;
  flightStatus:     FlightStatus;
  telemetry:        TelemetryData | null;
  batteryStatus:    BatteryStatus;
  batteryVoltage:   string;
  isSimulation:     boolean;
  isTelemetryStale: boolean;
  throttleValue:    number;
  config:           AppConfig;
  onArm:            () => void;
  onDisarm:         () => void;
  onSettingsOpen:   () => void;
}

type ConfirmState = 'idle' | 'confirm-arm';

const BATT_COLOR: Record<BatteryStatus, string> = {
  Normal:   'var(--green)',
  Low:      'var(--amber)',
  Critical: 'var(--red)',
  Unknown:  'var(--text-muted)',
};

const FS_CLASS: Record<FlightStatus, string> = {
  DISARMED: 'flight-status-badge--disarmed',
  ARMING:   'flight-status-badge--arming',
  ARMED:    'flight-status-badge--armed',
};

const StatusBar: FC<Props> = ({
  wsStatus,
  flightStatus,
  telemetry,
  batteryStatus,
  batteryVoltage,
  isSimulation,
  isTelemetryStale,
  throttleValue,
  onArm,
  onDisarm,
  onSettingsOpen,
}) => {
  const [confirmState, setConfirmState] = useState<ConfirmState>('idle');
  const [isFullscreen, setIsFullscreen] = useState(false);

  useEffect(() => {
    const onFsChange = () => setIsFullscreen(Boolean(document.fullscreenElement));
    document.addEventListener('fullscreenchange', onFsChange);
    return () => document.removeEventListener('fullscreenchange', onFsChange);
  }, []);

  const toggleFullscreen = useCallback(() => {
    if (!document.fullscreenElement) {
      document.documentElement.requestFullscreen?.().catch(() => {});
    } else {
      document.exitFullscreen?.().catch(() => {});
    }
  }, []);

  const wifiStatus     = wsStatus === 'connected' ? 'connected' : 'disconnected';
  const isConnected    = wsStatus === 'connected';
  const throttleIsZero = throttleValue < 0.02;
  const imuReady       = telemetry?.imu_ready ?? false;
  const isDisarmed     = flightStatus === 'DISARMED';
  const isArming       = flightStatus === 'ARMING';
  const canArm         = isConnected && throttleIsZero && imuReady && isDisarmed && !isTelemetryStale;

  const armBlockReason = (() => {
    if (!isConnected)      return 'WebSocket not connected';
    if (isTelemetryStale)  return 'Telemetry lost (>300 ms)';
    if (!throttleIsZero)   return 'Lower throttle to zero';
    if (!imuReady)         return 'IMU not ready';
    if (!isDisarmed)       return isArming ? 'Arming in progress…' : 'Already armed';
    return null;
  })();

  const handleArmClick    = useCallback(() => { if (canArm) setConfirmState('confirm-arm'); }, [canArm]);
  const handleDisarmClick = useCallback(() => { onDisarm(); }, [onDisarm]);
  const handleConfirm     = useCallback(() => {
    if (confirmState === 'confirm-arm') onArm();
    setConfirmState('idle');
  }, [confirmState, onArm]);
  const handleCancel = useCallback(() => setConfirmState('idle'), []);

  const modeClass =
    telemetry?.flight_mode === 'PREVIEW'
      ? 'flight-mode-badge--preview'
      : telemetry?.flight_mode === 'ANGLE'
        ? 'flight-mode-badge--angle'
        : '';

  return (
    <>
      {confirmState !== 'idle' && (
        <div className="confirm-overlay">
          <div className="confirm-dialog">
            <AlertTriangle size={24} className="confirm-icon" />
            <p className="confirm-text">
              Confirm ARM? Motors will spin. Clear the area and keep hands away from propellers.
            </p>
            <div className="confirm-buttons">
              <button className="btn btn--danger" onClick={handleConfirm}>Confirm</button>
              <button className="btn btn--secondary" onClick={handleCancel}>Cancel</button>
            </div>
          </div>
        </div>
      )}

      <header className="status-bar">
        {/* Title */}
        <div className="status-bar__title">
          <span className="app-title">ESP32 Mini Drone</span>
          {isSimulation && <span className="sim-badge">SIM</span>}
        </div>

        <div className="status-bar__divider" />

        {/* Indicators */}
        <div className="status-bar__indicators">
          <span className="indicator-group">
            <Wifi size={12} />
            <ConnectionIndicator status={wifiStatus} label="Wi-Fi" />
          </span>

          <div className="status-bar__divider" />

          <span className="indicator-group">
            <Radio size={12} />
            <ConnectionIndicator status={wsStatus} label="WS" />
          </span>

          <div className="status-bar__divider" />

          <span className="battery-display">
            <BatteryMedium size={13} style={{ color: BATT_COLOR[batteryStatus] }} />
            <span className="battery-voltage" style={{ color: BATT_COLOR[batteryStatus] }}>
              {telemetry ? batteryVoltage : '---'}
            </span>
            {batteryStatus === 'Critical' && (
              <AlertTriangle size={11} style={{ color: 'var(--red)' }} />
            )}
          </span>

          <div className="status-bar__divider" />

          {isTelemetryStale && telemetry && (
            <span className="stale-warn">
              <AlertTriangle size={11} />
              Telemetry Lost
            </span>
          )}

          <span className={`flight-status-badge ${FS_CLASS[flightStatus]}`} title={telemetry?.reason}>
            {flightStatus}
          </span>

          <span
            className={`flight-mode-badge ${modeClass}`}
            title={
              telemetry?.flight_mode === 'PREVIEW'
                ? 'PREVIEW mode: physical PWM disabled'
                : telemetry?.flight_mode === 'ANGLE'
                  ? 'ANGLE mode: physical motor control enabled'
                  : 'Waiting for firmware telemetry'
            }
          >
            {telemetry ? telemetry.flight_mode : '---'}
          </span>
        </div>

        {/* Compact ARM / DISARM + Settings */}
        <div className="status-bar__actions">
          <button
            className="btn btn--arm btn--xs"
            onClick={handleArmClick}
            disabled={!canArm || isArming}
            title={armBlockReason ?? 'ARM the drone'}
            aria-label="ARM"
          >
            <ShieldCheck size={13} />
            {isArming ? 'ARMING…' : 'ARM'}
          </button>

          <button
            className="btn btn--disarm btn--xs"
            onClick={handleDisarmClick}
            disabled={!isConnected}
            title="Emergency DISARM (one tap)"
            aria-label="DISARM"
          >
            <ShieldOff size={13} />
            DISARM
          </button>

          <button
            className="icon-btn"
            onClick={toggleFullscreen}
            title={isFullscreen ? 'Exit fullscreen' : 'Fullscreen'}
            aria-label={isFullscreen ? 'Exit fullscreen' : 'Enter fullscreen'}
          >
            {isFullscreen ? <Minimize2 size={16} /> : <Maximize2 size={16} />}
          </button>

          <button
            className="icon-btn"
            onClick={onSettingsOpen}
            title="Settings"
            aria-label="Open settings"
          >
            <Settings size={16} />
          </button>
        </div>
      </header>
    </>
  );
};

export default StatusBar;
