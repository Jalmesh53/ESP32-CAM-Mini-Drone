// ============================================================
// App.tsx – Root component that wires everything together.
// ============================================================
import { useState, useEffect, useRef, useCallback } from 'react';
import { DEFAULT_CONFIG, getCameraUrl } from './config/defaultConfig';
import { useWebSocket } from './hooks/useWebSocket';
import { useJoystick } from './hooks/useJoystick';
import { useTelemetry } from './hooks/useTelemetry';

import StatusBar       from './components/StatusBar';
import CameraFeed      from './components/CameraFeed';
import VirtualJoystick from './components/VirtualJoystick';
import TelemetryPanel  from './components/TelemetryPanel';
import SettingsPanel   from './components/SettingsPanel';

import { WifiOff } from 'lucide-react';
import type { AppConfig, JoystickValues } from './types/drone';
import './styles/global.css';
import './styles/dashboard.css';

export default function App() {
  // ── Config ──────────────────────────────────────────────
  const [config, setConfig] = useState<AppConfig>(DEFAULT_CONFIG);
  const [settingsOpen, setSettingsOpen] = useState(false);

  // ── WebSocket / simulation ───────────────────────────────
  const {
    wsStatus,
    flightStatus,
    telemetry,
    isTelemetryStale,
    wsLatencyMs,
    flightTimeSec,
    sendControl,
    sendArm,
    sendDisarm,
  } = useWebSocket(config);

  // ── Joysticks ────────────────────────────────────────────
  // LEFT: latchY=true for throttle (remains at released position), yaw springs to centre
  const leftJoystick = useJoystick({ latchY: true, expo: config.expoFactor });
  // RIGHT: both axes spring to centre
  const rightJoystick = useJoystick({ latchY: false, expo: config.expoFactor });
  const { reset: resetLeftJoystick } = leftJoystick;
  const { reset: resetRightJoystick } = rightJoystick;

  // ── Telemetry display values ─────────────────────────────
  const display = useTelemetry(telemetry, config, flightTimeSec, wsLatencyMs);

  // ── Control loop ─────────────────────────────────────────
  const joystickRef = useRef({ left: leftJoystick.output, right: rightJoystick.output });
  const sendControlRef = useRef(sendControl);
  const sendDisarmRef = useRef(sendDisarm);
  const wsStatusRef = useRef(wsStatus);
  const isPageVisibleRef = useRef(
    typeof document === 'undefined' ? true : document.visibilityState === 'visible'
  );

  useEffect(() => {
    joystickRef.current = { left: leftJoystick.output, right: rightJoystick.output };
  }, [leftJoystick.output, rightJoystick.output]);

  useEffect(() => {
    sendControlRef.current = sendControl;
  }, [sendControl]);

  useEffect(() => {
    sendDisarmRef.current = sendDisarm;
  }, [sendDisarm]);

  useEffect(() => {
    wsStatusRef.current = wsStatus;
  }, [wsStatus]);

  useEffect(() => {
    const intervalMs = 1000 / Math.max(1, config.controlRateHz);
    const id = setInterval(() => {
      // Immediately stop sending controls when disconnected or backgrounded
      if (!isPageVisibleRef.current) return;
      if (wsStatusRef.current !== 'connected') return;
      const { left, right } = joystickRef.current;
      const sens = config.joystickSensitivity;
      const values: JoystickValues = {
        throttle: left.y < 0 ? 0 : left.y, // throttle is 0-1 (latched Y, never negative)
        yaw:      left.x * sens,
        pitch:    right.y * sens,
        roll:     right.x * sens,
      };
      sendControlRef.current(values);
    }, intervalMs);
    return () => clearInterval(id);
  }, [config.controlRateHz, config.joystickSensitivity]);

  // ── Safety: disarm & stop controls when page is hidden ──
  useEffect(() => {
    const handleVisibilityChange = () => {
      const visible = document.visibilityState === 'visible';
      isPageVisibleRef.current = visible;
      if (!visible) {
        sendDisarmRef.current();
        resetLeftJoystick();
        resetRightJoystick();
      }
    };

    const handlePageHide = () => {
      isPageVisibleRef.current = false;
      sendDisarmRef.current();
      resetLeftJoystick();
      resetRightJoystick();
    };

    document.addEventListener('visibilitychange', handleVisibilityChange);
    window.addEventListener('pagehide', handlePageHide);
    return () => {
      document.removeEventListener('visibilitychange', handleVisibilityChange);
      window.removeEventListener('pagehide', handlePageHide);
    };
  }, [resetLeftJoystick, resetRightJoystick]);

  // ── Reset joysticks on disconnect ────────────────────────
  useEffect(() => {
    if (wsStatus === 'disconnected' || wsStatus === 'error') {
      resetLeftJoystick();
      resetRightJoystick();
    }
  }, [wsStatus, resetLeftJoystick, resetRightJoystick]);

  // ── ARM / DISARM handlers ────────────────────────────────
  const handleArm = useCallback(() => {
    // Extra guard: throttle must be ~0, IMU ready, telemetry fresh
    const thr = joystickRef.current.left.y;
    if (thr > 0.02) return;
    if (!telemetry?.imu_ready || isTelemetryStale) return;
    sendArm();
  }, [sendArm, telemetry?.imu_ready, isTelemetryStale]);

  const handleDisarm = useCallback(() => {
    sendDisarm();
    resetLeftJoystick();
    resetRightJoystick();
  }, [sendDisarm, resetLeftJoystick, resetRightJoystick]);

  // ── Battery status (derived from display) ────────────────
  const batteryStatus = display.batteryStatus;

  // ── Throttle (0-1) for arm interlock display ─────────────
  const throttleValue = Math.max(0, leftJoystick.output.y);

  return (
    <div className="app">
      {/* Portrait rotation hint */}
      <div className="rotate-hint">
        <div className="rotate-hint__inner">
          <span className="rotate-hint__icon">📱</span>
          <p>Rotate device to landscape for best experience</p>
        </div>
      </div>

      {/* Main dashboard (landscape) */}
      <div className="dashboard">
        {/* DISCONNECT BANNER */}
        {(wsStatus === 'disconnected' || wsStatus === 'error') && (
          <div className="disconnect-banner">
            <WifiOff size={14} />
            {wsStatus === 'error' ? 'Connection error — retrying…' : 'Disconnected — attempting to reconnect…'}
          </div>
        )}

        {/* TOP: Status bar */}
        <StatusBar
          wsStatus={wsStatus}
          flightStatus={flightStatus}
          telemetry={telemetry}
          batteryStatus={batteryStatus}
          batteryVoltage={display.batteryVoltage}
          isSimulation={config.simulationMode}
          isTelemetryStale={isTelemetryStale}
          throttleValue={throttleValue}
          config={config}
          onArm={handleArm}
          onDisarm={handleDisarm}
          onSettingsOpen={() => setSettingsOpen(true)}
        />

        {/* MAIN AREA */}
        <div className="dashboard__main">
          {/* LEFT column – throttle & yaw joystick only */}
          <div className="dashboard__left">
            <VirtualJoystick
              knobPos={leftJoystick.knobPos}
              xValue={leftJoystick.output.x}
              yValue={Math.max(0, leftJoystick.output.y)}
              topLabel="THR ↑"
              bottomLabel="THR ↓"
              leftLabel="YAW L"
              rightLabel="YAW R"
              title="Throttle / Yaw"
              handlers={leftJoystick.handlers}
              isThrottle
            />
          </div>

          {/* CENTRE – camera on top, telemetry panel below */}
          <div className="dashboard__centre">
            <CameraFeed
              streamUrl={getCameraUrl(config)}
              isSimulation={config.simulationMode}
            />
            <TelemetryPanel
              telemetry={telemetry}
              display={display}
              wsStatus={wsStatus}
              flightStatus={flightStatus}
              batteryStatus={batteryStatus}
              isTelemetryStale={isTelemetryStale}
            />
          </div>

          {/* RIGHT column – pitch & roll joystick only */}
          <div className="dashboard__right">
            <VirtualJoystick
              knobPos={rightJoystick.knobPos}
              xValue={rightJoystick.output.x}
              yValue={rightJoystick.output.y}
              topLabel="FWD"
              bottomLabel="BWD"
              leftLabel="ROLL L"
              rightLabel="ROLL R"
              title="Pitch / Roll"
              handlers={rightJoystick.handlers}
            />
          </div>
        </div>
      </div>

      {/* Settings overlay */}
      {settingsOpen && (
        <SettingsPanel
          config={config}
          onSave={(newConfig) => setConfig(newConfig)}
          onClose={() => setSettingsOpen(false)}
        />
      )}
    </div>
  );
}
