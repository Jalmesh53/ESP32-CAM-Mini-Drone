import type { AppConfig } from '../types/drone';

// Default ESP32-CAM access-point configuration
// Change espIp to match your firmware when doing hardware tests.
export const DEFAULT_CONFIG: AppConfig = {
  espIp: '192.168.4.1',
  wsPort: 81,
  wsEndpoint: '/ws',
  cameraPort: 82,
  cameraEndpoint: '/stream',
  controlRateHz: 20,
  joystickSensitivity: 1.0,
  expoFactor: 0.0,         // 0 = linear, 1 = maximum expo
  batteryWarnVoltage: 3.6,
  batteryCritVoltage: 3.4,
  simulationMode: false,
};

// Computed URL helpers
export const getWsUrl = (config: AppConfig): string =>
  `ws://${config.espIp}:${config.wsPort}${config.wsEndpoint}`;

export const getCameraUrl = (config: AppConfig): string =>
  `http://${config.espIp}:${config.cameraPort}${config.cameraEndpoint}`;

export const getImuCalUrl = (config: AppConfig): string =>
  `http://${config.espIp}/`;

export const getOtaUrl = (config: AppConfig): string =>
  `http://${config.espIp}/update`;
