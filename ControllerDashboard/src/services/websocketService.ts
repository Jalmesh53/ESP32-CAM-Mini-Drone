// ============================================================
// websocketService.ts
// Manages the WebSocket lifecycle with reconnect and backpressure guard.
// ============================================================
import { parseIncomingMessage } from '../config/protocol';
import type { ControlMessage, IncomingMessage, OutgoingMessage } from '../types/drone';

export type WsStatus = 'connecting' | 'connected' | 'disconnected' | 'error';

export interface WsServiceCallbacks {
  onStatusChange: (status: WsStatus) => void;
  onMessage:      (msg: IncomingMessage) => void;
  onError:        (err: string) => void;
}

const RECONNECT_BASE_MS  = 1500;
const RECONNECT_MAX_MS   = 15000;
const CONNECT_TIMEOUT_MS = 5000;

class WebSocketService {
  private ws: WebSocket | null = null;
  private callbacks: WsServiceCallbacks | null = null;
  private url = '';

  private reconnectTimer: ReturnType<typeof setTimeout> | null = null;
  private connectTimeout: ReturnType<typeof setTimeout> | null = null;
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

  /**
   * Send a real-time control packet.
   * Drops the packet if the socket has unsent buffered data so stale
   * control packets never accumulate.
   */
  sendControl(msg: ControlMessage): boolean {
    if (this.ws?.readyState !== WebSocket.OPEN) return false;
    if (this.ws.bufferedAmount > 0) return false;
    try {
      this.ws.send(JSON.stringify(msg));
      return true;
    } catch {
      return false;
    }
  }

  /** Send an urgent command (arm_request / disarm_request) unconditionally when open. */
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
    };

    this.ws.onclose = () => {
      this._clearConnectTimeout();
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
      if (typeof event.data !== 'string') return;
      const msg = parseIncomingMessage(event.data);
      if (msg) {
        this.callbacks?.onMessage(msg);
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

  private _clearConnectTimeout(): void {
    if (this.connectTimeout !== null) {
      clearTimeout(this.connectTimeout);
      this.connectTimeout = null;
    }
  }

  private _clearTimers(): void {
    this._clearConnectTimeout();
    if (this.reconnectTimer !== null) {
      clearTimeout(this.reconnectTimer);
      this.reconnectTimer = null;
    }
  }
}

// Singleton – one connection per app lifetime
export const wsService = new WebSocketService();
