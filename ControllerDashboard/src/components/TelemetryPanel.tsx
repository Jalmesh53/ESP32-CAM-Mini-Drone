// TelemetryPanel.tsx – compact instrumentation grid for lower-middle section
import type { FC } from 'react';
import { AlertTriangle } from 'lucide-react';
import type { TelemetryData, BatteryStatus, FlightStatus } from '../types/drone';
import type { TelemetryDisplay } from '../hooks/useTelemetry';
import type { WsStatus } from '../services/websocketService';

interface Props {
  telemetry:        TelemetryData | null;
  display:          TelemetryDisplay;
  wsStatus:         WsStatus;
  flightStatus:     FlightStatus;
  batteryStatus:    BatteryStatus;
  isTelemetryStale: boolean;
}

const BATT_COLOR: Record<BatteryStatus, string> = {
  Normal:   'var(--green)',
  Low:      'var(--amber)',
  Critical: 'var(--red)',
  Unknown:  'var(--text-muted)',
};

const Cell: FC<{ label: string; value: string; color?: string; title?: string }> = ({ label, value, color, title }) => (
  <div className="telem-cell" title={title}>
    <span className="telem-label">{label}</span>
    <span className="telem-value" style={color ? { color } : undefined}>{value}</span>
  </div>
);

const TelemetryPanel: FC<Props> = ({
  telemetry, display, wsStatus, flightStatus, batteryStatus, isTelemetryStale,
}) => {
  const imuColor = telemetry
    ? (telemetry.imu_ready ? 'var(--green)' : 'var(--red)')
    : 'var(--text-muted)';

  const wsColor =
    wsStatus === 'connected'
      ? 'var(--green)'
      : wsStatus === 'connecting'
        ? 'var(--amber)'
        : 'var(--red)';

  const wifiColor = wsStatus === 'connected' ? 'var(--green)' : 'var(--red)';

  const fsColor =
    flightStatus === 'ARMED'
      ? 'var(--green)'
      : flightStatus === 'ARMING'
        ? 'var(--amber)'
        : 'var(--text-secondary)';

  const modeColor = telemetry?.flight_mode === 'PREVIEW'
    ? 'var(--amber)'
    : telemetry?.flight_mode === 'ANGLE'
      ? 'var(--green)'
      : undefined;

  return (
    <div className={`telemetry-panel ${isTelemetryStale && telemetry ? 'telemetry-panel--stale' : ''}`}>
      <div className="telemetry-panel__header">
        <span className="telemetry-panel__title">Telemetry</span>
        {isTelemetryStale && telemetry && (
          <span className="stale-warn">
            <AlertTriangle size={11} />
            Telemetry Lost
          </span>
        )}
      </div>

      <div className="telem-grid">
        <Cell label="Batt"     value={display.batteryVoltage} color={BATT_COLOR[batteryStatus]} />
        <Cell label="Status"   value={telemetry ? display.batteryStatus : '---'} color={BATT_COLOR[batteryStatus]} />
        <Cell label="Throttle" value={display.throttlePct} />
        <Cell label="Time"     value={display.flightTime} />
        <Cell
          label="Mode"
          value={display.flightMode}
          color={modeColor}
          title={
            telemetry?.flight_mode === 'PREVIEW'
              ? 'PREVIEW: physical PWM disabled'
              : telemetry?.flight_mode === 'ANGLE'
                ? 'ANGLE: physical motor control enabled'
                : undefined
          }
        />

        <Cell label="Pitch"    value={display.pitch} />
        <Cell label="Roll"     value={display.roll} />
        <Cell label="Yaw"      value={display.yaw} />
        <Cell label="RSSI"     value={display.wifiRssi} />
        <Cell label="Latency"  value={display.wsLatency} />

        <Cell label="Wi-Fi"    value={wsStatus === 'connected' ? 'Conn' : 'Disc'} color={wifiColor} />
        <Cell label="WS"       value={wsStatus === 'connected' ? 'Conn' : wsStatus} color={wsColor} />
        <Cell label="IMU"      value={telemetry ? (telemetry.imu_ready ? 'Ready' : 'Err') : '---'} color={imuColor} />
        <Cell label="Flight"   value={flightStatus} color={fsColor} title={telemetry?.reason} />
        <Cell label="M1–M4"    value={display.motors} title="M1: Front Left · M2: Front Right · M3: Rear Left · M4: Rear Right" />
      </div>
    </div>
  );
};

export default TelemetryPanel;
