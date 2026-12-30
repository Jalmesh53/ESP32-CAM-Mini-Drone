// ============================================================
// SettingsPanel.tsx
// Full-screen overlay for editing AppConfig.
// ============================================================
import { type FC, useState, useCallback } from 'react';
import { X, AlertTriangle, ExternalLink } from 'lucide-react';
import { getImuCalUrl, getOtaUrl } from '../config/defaultConfig';
import type { AppConfig } from '../types/drone';

interface Props {
  config:   AppConfig;
  onSave:   (config: AppConfig) => void;
  onClose:  () => void;
}

const SettingsPanel: FC<Props> = ({ config, onSave, onClose }) => {
  const [local, setLocal] = useState<AppConfig>({ ...config });
  const [hwConfirm, setHwConfirm] = useState(false);

  const set = <K extends keyof AppConfig>(key: K, value: AppConfig[K]) =>
    setLocal((prev) => ({ ...prev, [key]: value }));

  const handleSimToggle = useCallback((toSim: boolean) => {
    if (!toSim && !hwConfirm) {
      setHwConfirm(true);
      return;
    }
    set('simulationMode', toSim);
    setHwConfirm(false);
  }, [hwConfirm]);

  const handleSave = useCallback(() => {
    onSave(local);
    onClose();
  }, [local, onSave, onClose]);

  return (
    <div className="settings-overlay" role="dialog" aria-modal="true" aria-label="Settings">
      <div className="settings-panel">
        {/* Header */}
        <div className="settings-panel__header">
          <h2 className="settings-panel__title">Settings</h2>
          <button className="icon-btn" onClick={onClose} aria-label="Close settings">
            <X size={20} />
          </button>
        </div>

        <div className="settings-panel__body">

          {/* Mode selector */}
          <section className="settings-section">
            <h3 className="settings-section__title">Operating Mode</h3>
            <div className="settings-mode-row">
              <button
                className={`btn ${local.simulationMode ? 'btn--primary' : 'btn--secondary'}`}
                onClick={() => handleSimToggle(true)}
              >
                Simulation
              </button>
              <button
                className={`btn ${!local.simulationMode ? 'btn--danger' : 'btn--secondary'}`}
                onClick={() => handleSimToggle(false)}
              >
                Hardware
              </button>
            </div>
            {hwConfirm && (
              <div className="settings-hw-warning">
                <AlertTriangle size={16} />
                <span>Switch to Hardware Mode? Commands will be sent to the real ESP32. Confirm:</span>
                <button className="btn btn--danger btn--sm" onClick={() => { set('simulationMode', false); setHwConfirm(false); }}>
                  Yes, Hardware Mode
                </button>
                <button className="btn btn--secondary btn--sm" onClick={() => setHwConfirm(false)}>
                  Cancel
                </button>
              </div>
            )}
          </section>

          {/* Connection */}
          <section className="settings-section">
            <h3 className="settings-section__title">ESP32 Connection</h3>
            <Field label="ESP32 IP Address" value={local.espIp}
              onChange={(v) => set('espIp', v)} placeholder="192.168.4.1" />
            <NumberField label="WebSocket Port" value={local.wsPort}
              onChange={(v) => set('wsPort', v)} min={1} max={65535} />
            <Field label="WebSocket Endpoint" value={local.wsEndpoint}
              onChange={(v) => set('wsEndpoint', v)} placeholder="/ws" />
            <NumberField label="Camera Stream Port" value={local.cameraPort}
              onChange={(v) => set('cameraPort', v)} min={1} max={65535} />
            <Field label="Camera Stream Endpoint" value={local.cameraEndpoint}
              onChange={(v) => set('cameraEndpoint', v)} placeholder="/stream" />
          </section>

          {/* Firmware Utilities */}
          <section className="settings-section">
            <h3 className="settings-section__title">Firmware Utilities</h3>
            <div className="settings-mode-row">
              <a
                className="btn btn--secondary btn--sm"
                href={getImuCalUrl(local)}
                target="_blank"
                rel="noopener noreferrer"
              >
                <ExternalLink size={13} /> IMU Calibration
              </a>
              <a
                className="btn btn--secondary btn--sm"
                href={getOtaUrl(local)}
                target="_blank"
                rel="noopener noreferrer"
              >
                <ExternalLink size={13} /> OTA Update
              </a>
            </div>
          </section>

          {/* Control */}
          <section className="settings-section">
            <h3 className="settings-section__title">Control</h3>
            <NumberField label="Control Rate (Hz)" value={local.controlRateHz}
              onChange={(v) => set('controlRateHz', v)} min={5} max={50} />
            <NumberField label="Joystick Sensitivity" value={local.joystickSensitivity}
              onChange={(v) => set('joystickSensitivity', v)} min={0.1} max={2} step={0.05} />
            <NumberField label="Expo Factor (0 = linear)" value={local.expoFactor}
              onChange={(v) => set('expoFactor', v)} min={0} max={1} step={0.05} />
          </section>

          {/* Battery */}
          <section className="settings-section">
            <h3 className="settings-section__title">Battery Thresholds</h3>
            <NumberField label="Warn Voltage (V)" value={local.batteryWarnVoltage}
              onChange={(v) => set('batteryWarnVoltage', v)} min={3.0} max={4.2} step={0.05} />
            <NumberField label="Critical Voltage (V)" value={local.batteryCritVoltage}
              onChange={(v) => set('batteryCritVoltage', v)} min={3.0} max={4.2} step={0.05} />
          </section>

        </div>

        {/* Footer */}
        <div className="settings-panel__footer">
          <button className="btn btn--primary" onClick={handleSave}>Save & Apply</button>
          <button className="btn btn--secondary" onClick={onClose}>Cancel</button>
        </div>
      </div>
    </div>
  );
};

// ── Helper sub-components ─────────────────────────────────

interface FieldProps {
  label:       string;
  value:       string;
  onChange:    (v: string) => void;
  placeholder?: string;
}

const Field: FC<FieldProps> = ({ label, value, onChange, placeholder }) => (
  <label className="settings-field">
    <span className="settings-field__label">{label}</span>
    <input
      className="settings-field__input"
      type="text"
      value={value}
      onChange={(e) => onChange(e.target.value)}
      placeholder={placeholder}
      spellCheck={false}
    />
  </label>
);

interface NumberFieldProps {
  label:    string;
  value:    number;
  onChange: (v: number) => void;
  min:      number;
  max:      number;
  step?:    number;
}

const NumberField: FC<NumberFieldProps> = ({ label, value, onChange, min, max, step = 1 }) => (
  <label className="settings-field">
    <span className="settings-field__label">{label}</span>
    <input
      className="settings-field__input settings-field__input--number"
      type="number"
      value={value}
      min={min}
      max={max}
      step={step}
      onChange={(e) => {
        const v = parseFloat(e.target.value);
        if (!isNaN(v)) onChange(v);
      }}
    />
  </label>
);

export default SettingsPanel;
