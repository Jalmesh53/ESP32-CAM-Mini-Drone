// ============================================================
// simulationService.ts
// Provides fake telemetry + ack responses for simulation mode.
// All simulation state lives here; never touches real hardware.
// ============================================================
import type { TelemetryData, FlightMode } from '../types/drone';

export type SimAckCallback = (command: 'arm' | 'disarm', success: boolean, message: string) => void;
export type SimTelemetryCallback = (data: TelemetryData) => void;

class SimulationService {
  private telemetryTimer: ReturnType<typeof setInterval> | null = null;
  private onTelemetry: SimTelemetryCallback | null = null;
  private onAck: SimAckCallback | null = null;

  private armed = false;
  private flightMode: FlightMode = 'ANGLE';

  // Drift accumulators for a natural-looking oscillation
  private pitchDrift = 0;
  private rollDrift  = 0;
  private yawDrift   = 0;
  private voltage    = 3.95;
  private throttle   = 0;

  start(onTelemetry: SimTelemetryCallback, onAck: SimAckCallback): void {
    this.onTelemetry = onTelemetry;
    this.onAck = onAck;
    this.armed = false;
    this.voltage = 3.95;
    this._startLoop();
  }

  stop(): void {
    if (this.telemetryTimer !== null) {
      clearInterval(this.telemetryTimer);
      this.telemetryTimer = null;
    }
    this.onTelemetry = null;
    this.onAck = null;
  }

  updateThrottle(throttle: number): void {
    this.throttle = throttle;
  }

  handleArmRequest(): void {
    setTimeout(() => {
      this.armed = true;
      this.onAck?.('arm', true, 'Armed (simulation)');
    }, 300);
  }

  handleDisarmRequest(): void {
    setTimeout(() => {
      this.armed = false;
      this.onAck?.('disarm', true, 'Disarmed (simulation)');
    }, 150);
  }

  // ── private ─────────────────────────────────────────────

  private _startLoop(): void {
    if (this.telemetryTimer !== null) clearInterval(this.telemetryTimer);
    this.telemetryTimer = setInterval(() => this._tick(), 100); // 10 Hz sim telemetry
  }

  private _tick(): void {
    // Slow voltage drain when armed
    if (this.armed && this.throttle > 0) {
      this.voltage -= 0.00005 * this.throttle;
    }
    this.voltage = Math.max(3.3, this.voltage);

    // Gentle random walk for attitude
    this.pitchDrift += (Math.random() - 0.5) * 0.3;
    this.rollDrift  += (Math.random() - 0.5) * 0.3;
    this.yawDrift   += (Math.random() - 0.5) * 0.2;

    // Soft-clamp drift so it doesn't wander too far
    this.pitchDrift = Math.tanh(this.pitchDrift / 5) * 5;
    this.rollDrift  = Math.tanh(this.rollDrift  / 5) * 5;
    this.yawDrift   = Math.tanh(this.yawDrift   / 10) * 10;

    const mPct = this.armed ? Math.round(this.throttle * 100) : 0;
    const rssi = Math.round(-45 + (Math.random() - 0.5) * 4);

    const data: TelemetryData = {
      armed:           this.armed,
      battery_voltage: parseFloat(this.voltage.toFixed(3)),
      pitch:           parseFloat(this.pitchDrift.toFixed(2)),
      roll:            parseFloat(this.rollDrift.toFixed(2)),
      yaw:             parseFloat(this.yawDrift.toFixed(2)),
      throttle:        parseFloat(this.throttle.toFixed(3)),
      imu_ready:       true,
      flight_mode:     this.flightMode,
      reason:          this.armed ? 'Armed (Sim)' : 'Disarmed (Sim)',
      wifi_rssi:       rssi,
      motors:          [mPct, mPct, mPct, mPct],
      timestamp:       Date.now(),
    };

    this.onTelemetry?.(data);
  }
}

export const simService = new SimulationService();
