// ============================================================
// useWebSocket.ts
// Hook that bridges wsService / simService to React state.
// ============================================================
import { useCallback, useEffect, useRef, useState } from 'react';
import { wsService, type WsStatus } from '../services/websocketService';
import { simService } from '../services/simulationService';
import { buildControlMessage, buildArmRequest, buildDisarmRequest } from '../config/protocol';
import type { AppConfig, TelemetryData, JoystickValues, FlightStatus } from '../types/drone';
import type { IncomingMessage } from '../types/drone';
import { getWsUrl } from '../config/defaultConfig';

const STALE_TELEMETRY_MS = 3000;

export interface UseWebSocketReturn {
  wsStatus:      WsStatus;
  flightStatus:  FlightStatus;
  telemetry:     TelemetryData | null;
  isTelemetryStale: boolean;
  lastAckMessage: string;
  wsLatencyMs:   number | null;
  flightTimeSec: number;
  sendControl:   (values: JoystickValues) => void;
  sendArm:       () => void;
  sendDisarm:    () => void;
  connect:       () => void;
  disconnect:    () => void;
}

export function useWebSocket(config: AppConfig): UseWebSocketReturn {
  const [wsStatus,   setWsStatus]   = useState<WsStatus>('disconnected');
  const [flightStatus, setFlightStatus] = useState<FlightStatus>('DISARMED');
  const [telemetry,  setTelemetry]  = useState<TelemetryData | null>(null);
  const [isTelemetryStale, setIsStale] = useState(false);
  const [lastAckMessage, setLastAckMessage] = useState('');
  const [wsLatencyMs, setWsLatencyMs] = useState<number | null>(null);
  const [flightTimeSec, setFlightTimeSec] = useState(0);

  const staleTimer  = useRef<ReturnType<typeof setTimeout> | null>(null);
  const configRef   = useRef(config);
  configRef.current = config;

  // ── incoming message handler ─────────────────────────────
  const handleMessage = useCallback((msg: IncomingMessage) => {
    if (msg.type === 'telemetry') {
      const data: TelemetryData = { ...msg, timestamp: Date.now() };
      setTelemetry(data);
      setFlightStatus(data.armed ? 'ARMED' : 'DISARMED');
      setIsStale(false);

      // Reset stale timer
      if (staleTimer.current) clearTimeout(staleTimer.current);
      staleTimer.current = setTimeout(() => setIsStale(true), STALE_TELEMETRY_MS);
    } else if (msg.type === 'ack') {
      setLastAckMessage(msg.message);
      if (msg.command === 'arm') {
        setFlightStatus(msg.success ? 'ARMED' : 'DISARMED');
      } else if (msg.command === 'disarm') {
        setFlightStatus('DISARMED');
      }
    }
  }, []);

  // ── connection lifecycle ────────────────────────────────
  const connect = useCallback(() => {
    if (configRef.current.simulationMode) {
      setWsStatus('connected');
      simService.start(
        (data) => {
          setWsLatencyMs(Math.round(10 + Math.random() * 6));
          handleMessage({
            type:            'telemetry',
            armed:           data.armed,
            battery_voltage: data.battery_voltage ?? 0,
            pitch:           data.pitch    ?? 0,
            roll:            data.roll     ?? 0,
            yaw:             data.yaw      ?? 0,
            throttle:        data.throttle ?? 0,
            imu_ready:       data.imu_ready,
            flight_mode:     data.flight_mode,
            wifi_rssi:       data.wifi_rssi,
            motors:          data.motors,
          });
        },
        (command, success, message) => handleMessage({ type: 'ack', command, success, message })
      );
    } else {
      wsService.connect(getWsUrl(configRef.current), {
        onStatusChange: setWsStatus,
        onMessage:      handleMessage,
        onError:        (err) => console.warn('[WS]', err),
      });
    }
  }, [handleMessage]);

  const disconnect = useCallback(() => {
    if (configRef.current.simulationMode) {
      simService.stop();
      setWsStatus('disconnected');
    } else {
      wsService.disconnect();
    }
    // Safety: reset flight status on disconnect
    setFlightStatus('DISARMED');
    setTelemetry(null);
    setIsStale(false);
    if (staleTimer.current) clearTimeout(staleTimer.current);
  }, []);

  // ── auto-connect on mount / config change ───────────────
  useEffect(() => {
    connect();
    return () => {
      disconnect();
    };
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [config.simulationMode, config.espIp, config.wsEndpoint]);

  // ── Reset state on disconnection ────────────────────────
  useEffect(() => {
    if (wsStatus === 'disconnected' || wsStatus === 'error') {
      setFlightStatus('DISARMED');
      setWsLatencyMs(null);
    }
  }, [wsStatus]);

  // ── Flight timer (counts up while ARMED) ────────────────
  useEffect(() => {
    if (flightStatus !== 'ARMED') {
      setFlightTimeSec(0);
      return;
    }
    const id = setInterval(() => setFlightTimeSec((s) => s + 1), 1000);
    return () => clearInterval(id);
  }, [flightStatus]);

  // ── outgoing helpers ────────────────────────────────────
  const sendControl = useCallback((values: JoystickValues) => {
    if (config.simulationMode) {
      simService.updateThrottle(values.throttle);
      return;
    }
    if (wsStatus !== 'connected') return;
    wsService.send(buildControlMessage(values));
  }, [config.simulationMode, wsStatus]);

  const sendArm = useCallback(() => {
    if (config.simulationMode) {
      setFlightStatus('ARMING');
      simService.handleArmRequest();
      return;
    }
    if (wsStatus !== 'connected') return;
    setFlightStatus('ARMING');
    wsService.send(buildArmRequest());
  }, [config.simulationMode, wsStatus]);

  const sendDisarm = useCallback(() => {
    if (config.simulationMode) {
      simService.handleDisarmRequest();
      return;
    }
    if (wsStatus !== 'connected') return;
    wsService.send(buildDisarmRequest());
  }, [config.simulationMode, wsStatus]);

  return {
    wsStatus,
    flightStatus,
    telemetry,
    isTelemetryStale,
    lastAckMessage,
    wsLatencyMs,
    flightTimeSec,
    sendControl,
    sendArm,
    sendDisarm,
    connect,
    disconnect,
  };
}
