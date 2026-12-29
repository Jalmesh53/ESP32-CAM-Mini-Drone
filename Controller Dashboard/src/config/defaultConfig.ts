import type { AppConfig } from '../types/drone';

// Default ESP32-CAM access-point configuration
// Change espIp to match your firmware when doing hardware tests.
export const DEFAULT_CONFIG: AppConfig = {
  espIp: '192.168.4.1',
  wsEndpoint: '/ws',
  cameraEndpoint: '/stream',
  controlRateHz: 20,
  joystickSensitivity: 1.0,
  expoFactor: 0.0,         // 0 = linear, 1 = maximum expo
  batteryWarnVoltage: 3.6,
  batteryCritVoltage: 3.4,
  simulationMode: true,    // Start in simulation until hardware is ready
};

// Computed URL helpers
export const getWsUrl = (config: AppConfig): string =>
  `ws://${config.espIp}${config.wsEndpoint}`;

export const getCameraUrl = (config: AppConfig): string =>
  `http://${config.espIp}${config.cameraEndpoint}`;
