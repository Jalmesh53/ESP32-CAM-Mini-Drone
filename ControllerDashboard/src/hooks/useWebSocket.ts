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

const STALE_TELEMETRY_MS = 300;

export interface UseWebSocketReturn {
  wsStatus:         WsStatus;
  flightStatus:     FlightStatus;
  telemetry:        TelemetryData | null;
  isTelemetryStale: boolean;
  lastAckMessage:   string;
  wsLatencyMs:      number | null;
  flightTimeSec:    number;
  sendControl:      (values: JoystickValues) => void;
  sendArm:          () => void;
  sendDisarm:       () => void;
  connect:          () => void;
  disconnect:       () => void;
}

export function useWebSocket(config: AppConfig): UseWebSocketReturn {
  const [wsStatus,   setWsStatus]   = useState<WsStatus>('disconnected');
  const [flightStatus, setFlightStatus] = useState<FlightStatus>('DISARMED');
  const [telemetry,  setTelemetry]  = useState<TelemetryData | null>(null);
  const [isTelemetryStale, setIsStale] = useState(false);
  const [lastAckMessage, setLastAckMessage] = useState('');
  const [wsLatencyMs, setWsLatencyMs] = useState<number | null>(null);
  const [flightTimeSec, setFlightTimeSec] = useState(0);

  const staleTimer = useRef<ReturnType<typeof setTimeout> | null>(null);
  const configRef  = useRef(config);

  useEffect(() => {
    configRef.current = config;
  }, [config]);

  const handleStatusChange = useCallback((status: WsStatus) => {
    setWsStatus(status);
    if (status === 'disconnected' || status === 'error') {
      // Safety: never remain armed/arming on disconnect; never auto-arm on reconnect
      setFlightStatus('DISARMED');
      setWsLatencyMs(null);
      setIsStale(false);
      if (staleTimer.current) {
        clearTimeout(staleTimer.current);
        staleTimer.current = null;
      }
    }
  }, []);

  // ── incoming message handler ─────────────────────────────
  const handleMessage = useCallback((msg: IncomingMessage) => {
    if (msg.type === 'telemetry') {
      const data: TelemetryData = { ...msg, timestamp: Date.now() };
      setTelemetry(data);
      // Firmware telemetry is the source of truth
      setFlightStatus(data.armed ? 'ARMED' : 'DISARMED');
      setIsStale(false);

      // Display telemetry loss after 300 ms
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
      handleStatusChange('connected');
      simService.start(
        (data) => {
          setWsLatencyMs(Math.round(10 + Math.random() * 6));
          handleMessage({
            type:            'telemetry',
            armed:           data.armed,
            battery_voltage: data.battery_voltage,
            pitch:           data.pitch,
            roll:            data.roll,
            yaw:             data.yaw,
            throttle:        data.throttle,
            imu_ready:       data.imu_ready,
            flight_mode:     data.flight_mode,
            reason:          data.reason,
            wifi_rssi:       data.wifi_rssi,
            motors:          data.motors,
          });
        },
        (command, success, message) => handleMessage({ type: 'ack', command, success, message })
      );
    } else {
      setWsLatencyMs(null);
      wsService.connect(getWsUrl(configRef.current), {
        onStatusChange: handleStatusChange,
        onMessage:      handleMessage,
        onError:        (err) => console.warn('[WS]', err),
      });
    }
  }, [handleMessage, handleStatusChange]);

  const disconnect = useCallback(() => {
    if (configRef.current.simulationMode) {
      simService.stop();
      handleStatusChange('disconnected');
    } else {
      wsService.disconnect();
    }
    setFlightStatus('DISARMED');
    setTelemetry(null);
    setIsStale(false);
    setWsLatencyMs(null);
    if (staleTimer.current) {
      clearTimeout(staleTimer.current);
      staleTimer.current = null;
    }
  }, [handleStatusChange]);

  // ── auto-connect on mount / config change ───────────────
  useEffect(() => {
    connect();
    return () => {
      disconnect();
    };
  }, [config.simulationMode, config.espIp, config.wsPort, config.wsEndpoint, connect, disconnect]);

  // ── Flight timer (counts up while ARMED) ────────────────
  useEffect(() => {
    if (flightStatus !== 'ARMED') {
      return;
    }
    const id = setInterval(() => setFlightTimeSec((s) => s + 1), 1000);
    return () => {
      clearInterval(id);
      setFlightTimeSec(0);
    };
  }, [flightStatus]);

  // ── outgoing helpers ────────────────────────────────────
  const sendControl = useCallback((values: JoystickValues) => {
    if (configRef.current.simulationMode) {
      simService.updateThrottle(values.throttle);
      return;
    }
    if (!wsService.isConnected) return;
    wsService.sendControl(buildControlMessage(values));
  }, []);

  const sendArm = useCallback(() => {
    if (configRef.current.simulationMode) {
      setFlightStatus('ARMING');
      simService.handleArmRequest();
      return;
    }
    if (!wsService.isConnected) return;
    setFlightStatus('ARMING');
    wsService.send(buildArmRequest());
  }, []);

  const sendDisarm = useCallback(() => {
    if (configRef.current.simulationMode) {
      simService.handleDisarmRequest();
      return;
    }
    if (!wsService.isConnected) return;
    wsService.send(buildDisarmRequest());
  }, []);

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
