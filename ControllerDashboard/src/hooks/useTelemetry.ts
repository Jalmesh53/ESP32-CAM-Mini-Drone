// ============================================================
// useTelemetry.ts
// Derives display-ready values from raw TelemetryData.
// ============================================================
import { useMemo } from 'react';
import type { TelemetryData, BatteryStatus, AppConfig } from '../types/drone';

export interface TelemetryDisplay {
  batteryVoltage: string;
  batteryStatus:  BatteryStatus;
  pitch:          string;
  roll:           string;
  yaw:            string;
  throttlePct:    string;
  flightMode:     string;
  flightTime:     string;
  wifiRssi:       string;
  wsLatency:      string;
  motors:         string;
}

function formatDuration(totalSec: number): string {
  const m = Math.floor(totalSec / 60).toString().padStart(2, '0');
  const s = (totalSec % 60).toString().padStart(2, '0');
  return `${m}:${s}`;
}

export function useTelemetry(
  telemetry: TelemetryData | null,
  config: AppConfig,
  flightTimeSec = 0,
  wsLatencyMs: number | null = null,
): TelemetryDisplay {
  return useMemo(() => {
    const flightTime = formatDuration(flightTimeSec);
    const wsLatency  = wsLatencyMs !== null ? `${wsLatencyMs} ms` : '-- ms';

    if (!telemetry) {
      return {
        batteryVoltage: '---',
        batteryStatus:  'Unknown',
        pitch:          '---',
        roll:           '---',
        yaw:            '---',
        throttlePct:    '---',
        flightMode:     '---',
        flightTime,
        wifiRssi:       '-- dBm',
        wsLatency,
        motors:         'M1–M4: --',
      };
    }

    const { battery_voltage, pitch, roll, yaw, throttle, flight_mode, wifi_rssi, motors } = telemetry;

    // Battery status – use configured thresholds, never fabricate status when null
    let batteryStatus: BatteryStatus = 'Unknown';
    if (battery_voltage !== null) {
      if (battery_voltage <= config.batteryCritVoltage)       batteryStatus = 'Critical';
      else if (battery_voltage <= config.batteryWarnVoltage)  batteryStatus = 'Low';
      else                                                    batteryStatus = 'Normal';
    }

    return {
      batteryVoltage: battery_voltage !== null ? `${battery_voltage.toFixed(2)} V` : '---',
      batteryStatus,
      pitch:          pitch  !== null ? `${pitch.toFixed(1)}°`    : '---',
      roll:           roll   !== null ? `${roll.toFixed(1)}°`     : '---',
      yaw:            yaw    !== null ? `${yaw.toFixed(1)}°`      : '---',
      throttlePct:    throttle !== null ? `${Math.round(throttle * 100)}%` : '---',
      flightMode:     flight_mode ?? '---',
      flightTime,
      wifiRssi:       wifi_rssi !== undefined && wifi_rssi !== null ? `${wifi_rssi} dBm` : '-- dBm',
      wsLatency,
      motors:         motors ? motors.map((m) => `${Math.round(m)}`).join('·') + '%' : '---',
    };
  }, [telemetry, config.batteryWarnVoltage, config.batteryCritVoltage, flightTimeSec, wsLatencyMs]);
}
