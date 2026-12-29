// ============================================================
// websocketService.ts
// Manages the WebSocket lifecycle with reconnect + heartbeat.
// ============================================================
import { buildHeartbeat } from '../config/protocol';
import type { IncomingMessage, OutgoingMessage } from '../types/drone';

export type WsStatus = 'connecting' | 'connected' | 'disconnected' | 'error';

export interface WsServiceCallbacks {
  onStatusChange: (status: WsStatus) => void;
  onMessage:      (msg: IncomingMessage) => void;
  onError:        (err: string) => void;
}

const HEARTBEAT_INTERVAL_MS = 2000;
const RECONNECT_BASE_MS     = 1500;
const RECONNECT_MAX_MS      = 15000;
const CONNECT_TIMEOUT_MS    = 5000;

class WebSocketService {
  private ws: WebSocket | null = null;
  private callbacks: WsServiceCallbacks | null = null;
  private url = '';

  private heartbeatTimer: ReturnType<typeof setInterval> | null = null;
  private reconnectTimer: ReturnType<typeof setTimeout>  | null = null;
  private connectTimeout: ReturnType<typeof setTimeout>  | null = null;
  private reconnectAttempts = 0;
  private intentionallyClosed = false;

  connect(url: string, callbacks: WsServiceCallbacks): void {
    this.url = url;
    this.callbacks = callbacks;
    this.intentionallyClosed = false;
    this.reconnectAttempts = 0;
    this._open();
  }

  disconnect(): void {
    this.intentionallyClosed = true;
    this._clearTimers();
    if (this.ws) {
      this.ws.close();
      this.ws = null;
    }
    this.callbacks?.onStatusChange('disconnected');
  }

  send(msg: OutgoingMessage): boolean {
    if (this.ws?.readyState === WebSocket.OPEN) {
      try {
        this.ws.send(JSON.stringify(msg));
        return true;
      } catch {
        return false;
      }
    }
    return false;
  }

  get isConnected(): boolean {
    return this.ws?.readyState === WebSocket.OPEN;
  }

  // ── private ─────────────────────────────────────────────

  private _open(): void {
    this._clearTimers();
    this.callbacks?.onStatusChange('connecting');

    try {
      this.ws = new WebSocket(this.url);
    } catch (e) {
      this.callbacks?.onError(`WebSocket init failed: ${e}`);
      this._scheduleReconnect();
      return;
    }

    // Timeout if connection hangs
    this.connectTimeout = setTimeout(() => {
      if (this.ws?.readyState !== WebSocket.OPEN) {
        this.ws?.close();
        this.callbacks?.onStatusChange('error');
        this.callbacks?.onError('Connection timed out');
        this._scheduleReconnect();
      }
    }, CONNECT_TIMEOUT_MS);

    this.ws.onopen = () => {
      this._clearConnectTimeout();
      this.reconnectAttempts = 0;
      this.callbacks?.onStatusChange('connected');
      this._startHeartbeat();
    };

    this.ws.onclose = () => {
      this._clearConnectTimeout();
      this._stopHeartbeat();
      if (!this.intentionallyClosed) {
        this.callbacks?.onStatusChange('disconnected');
        this._scheduleReconnect();
      }
    };

    this.ws.onerror = () => {
      this.callbacks?.onError('WebSocket error');
      this.callbacks?.onStatusChange('error');
    };

    this.ws.onmessage = (event) => {
      try {
        const msg = JSON.parse(event.data as string) as IncomingMessage;
        this.callbacks?.onMessage(msg);
      } catch {
        // ignore malformed frames
      }
    };
  }

  private _scheduleReconnect(): void {
    if (this.intentionallyClosed) return;
    const delay = Math.min(
      RECONNECT_BASE_MS * Math.pow(1.5, this.reconnectAttempts),
      RECONNECT_MAX_MS
    );
    this.reconnectAttempts++;
    this.reconnectTimer = setTimeout(() => this._open(), delay);
  }

  private _startHeartbeat(): void {
    this._stopHeartbeat();
    this.heartbeatTimer = setInterval(() => {
      this.send(buildHeartbeat());
    }, HEARTBEAT_INTERVAL_MS);
  }

  private _stopHeartbeat(): void {
    if (this.heartbeatTimer !== null) {
      clearInterval(this.heartbeatTimer);
      this.heartbeatTimer = null;
    }
  }

  private _clearConnectTimeout(): void {
    if (this.connectTimeout !== null) {
      clearTimeout(this.connectTimeout);
      this.connectTimeout = null;
    }
  }

  private _clearTimers(): void {
    this._stopHeartbeat();
    this._clearConnectTimeout();
    if (this.reconnectTimer !== null) {
      clearTimeout(this.reconnectTimer);
      this.reconnectTimer = null;
    }
  }
}

// Singleton – one connection per app lifetime
export const wsService = new WebSocketService();
