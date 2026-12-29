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
  // LEFT: latchY=true for throttle, yaw springs to centre
  const leftJoystick = useJoystick({ latchY: false, expo: config.expoFactor });
  // RIGHT: both axes spring to centre
  const rightJoystick = useJoystick({ latchY: false, expo: config.expoFactor });

  // ── Telemetry display values ─────────────────────────────
  const display = useTelemetry(telemetry, config, flightTimeSec, wsLatencyMs);

  // ── Control loop ─────────────────────────────────────────
  const joystickRef = useRef({ left: leftJoystick.output, right: rightJoystick.output });
  joystickRef.current = { left: leftJoystick.output, right: rightJoystick.output };

  const sendControlRef = useRef(sendControl);
  sendControlRef.current = sendControl;

  const wsStatusRef = useRef(wsStatus);
  wsStatusRef.current = wsStatus;

  useEffect(() => {
    const intervalMs = 1000 / Math.max(1, config.controlRateHz);
    const id = setInterval(() => {
      // Don't send while disconnected
      if (wsStatusRef.current !== 'connected') return;
      const { left, right } = joystickRef.current;
      const values: JoystickValues = {
        throttle: left.y < 0 ? 0 : left.y, // throttle is 0-1 (latched Y, never negative)
        yaw:      left.x,
        pitch:    right.y,
        roll:     right.x,
      };
      sendControlRef.current(values);
    }, intervalMs);
    return () => clearInterval(id);
  }, [config.controlRateHz]);

  // ── Reset joysticks on disconnect ────────────────────────
  useEffect(() => {
    if (wsStatus === 'disconnected' || wsStatus === 'error') {
      leftJoystick.reset();
      rightJoystick.reset();
    }
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [wsStatus]);

  // ── ARM / DISARM handlers ────────────────────────────────
  const handleArm = useCallback(() => {
    // Extra guard: throttle must be ~0
    const thr = joystickRef.current.left.y;
    if (thr > 0.02) return;
    sendArm();
  }, [sendArm]);

  const handleDisarm = useCallback(() => {
    sendDisarm();
    leftJoystick.reset();
    rightJoystick.reset();
  }, [sendDisarm, leftJoystick, rightJoystick]);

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
