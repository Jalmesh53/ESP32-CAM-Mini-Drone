// ============================================================
// useJoystick.ts
// Custom hook for a single virtual joystick.
// Handles pointer capture, clamping, and axis latching.
// ============================================================
import { useCallback, useRef, useState } from 'react';
import { clamp } from '../config/protocol';

export interface JoystickOutput {
  x: number;   // -1 → 1  (horizontal axis)
  y: number;   // -1 → 1  (vertical axis, positive = up)
}

export interface UseJoystickOptions {
  /**
   * If true the Y axis is latched (throttle behaviour):
   * value is kept at its current position on pointer-up.
   * X always returns to 0 on release.
   */
  latchY?: boolean;
  /** Expo factor 0 (linear) → 1 (maximum curve). Default 0. */
  expo?: number;
}

export interface JoystickHandlers {
  onPointerDown: (e: React.PointerEvent<HTMLElement>) => void;
  onPointerMove: (e: React.PointerEvent<HTMLElement>) => void;
  onPointerUp:   (e: React.PointerEvent<HTMLElement>) => void;
  onPointerCancel: (e: React.PointerEvent<HTMLElement>) => void;
}

export interface UseJoystickReturn {
  output: JoystickOutput;
  /** Normalised knob position (0–1 range, centre = 0.5/0.5) for the visual indicator */
  knobPos: { x: number; y: number };
  handlers: JoystickHandlers;
  /** Reset both axes to zero (call on disconnection) */
  reset: () => void;
}

function applyExpo(v: number, expo: number): number {
  if (expo <= 0) return v;
  const e = clamp(expo, 0, 1);
  return v * (1 - e) + Math.sign(v) * v * v * e;
}

export function useJoystick(options: UseJoystickOptions = {}): UseJoystickReturn {
  const { latchY = false, expo = 0 } = options;

  const [output, setOutput] = useState<JoystickOutput>({ x: 0, y: 0 });
  const [knobPos, setKnobPos] = useState({ x: 0.5, y: 0.5 });

  const baseRef    = useRef<{ cx: number; cy: number; r: number } | null>(null);
  const activeRef  = useRef<number | null>(null); // active pointer id
  const latchedY   = useRef<number>(0);           // latched throttle

  const updateFromPointer = useCallback(
    (clientX: number, clientY: number) => {
      if (!baseRef.current) return;
      const { cx, cy, r } = baseRef.current;

      const rawX = (clientX - cx) / r;
      const rawY = -(clientY - cy) / r; // screen-Y is inverted

      const dist  = Math.sqrt(rawX * rawX + rawY * rawY);
      const scale = dist > 1 ? 1 / dist : 1;
      const nx    = clamp(rawX * scale, -1, 1);
      const ny    = clamp(rawY * scale, -1, 1);

      const ex = applyExpo(nx, expo);
      const ey = applyExpo(ny, expo);

      latchedY.current = ey;
      setOutput({ x: ex, y: ey });
      setKnobPos({ x: (nx + 1) / 2, y: (1 - ny) / 2 });
    },
    [expo]
  );

  const onPointerDown = useCallback(
    (e: React.PointerEvent<HTMLElement>) => {
      if (activeRef.current !== null) return; // ignore extra touches
      e.preventDefault();
      e.stopPropagation();
      activeRef.current = e.pointerId;
      (e.currentTarget as HTMLElement).setPointerCapture(e.pointerId);

      const el  = e.currentTarget as HTMLElement;
      const rect = el.getBoundingClientRect();
      const r   = Math.min(rect.width, rect.height) / 2;
      baseRef.current = { cx: rect.left + rect.width / 2, cy: rect.top + rect.height / 2, r };

      updateFromPointer(e.clientX, e.clientY);
    },
    [updateFromPointer]
  );

  const onPointerMove = useCallback(
    (e: React.PointerEvent<HTMLElement>) => {
      if (e.pointerId !== activeRef.current) return;
      e.preventDefault();
      updateFromPointer(e.clientX, e.clientY);
    },
    [updateFromPointer]
  );

  const release = useCallback(() => {
    activeRef.current = null;
    baseRef.current   = null;
    // X always springs to 0; Y springs to 0 unless latched (throttle)
    const newY = latchY ? latchedY.current : 0;
    setOutput({ x: 0, y: newY });
    setKnobPos({ x: 0.5, y: latchY ? (1 - latchedY.current) / 2 : 0.5 });
  }, [latchY]);

  const onPointerUp     = useCallback((e: React.PointerEvent<HTMLElement>) => {
    if (e.pointerId !== activeRef.current) return;
    e.preventDefault();
    release();
  }, [release]);

  const onPointerCancel = useCallback((e: React.PointerEvent<HTMLElement>) => {
    if (e.pointerId !== activeRef.current) return;
    release();
  }, [release]);

  const reset = useCallback(() => {
    latchedY.current = 0;
    activeRef.current = null;
    baseRef.current   = null;
    setOutput({ x: 0, y: 0 });
    setKnobPos({ x: 0.5, y: 0.5 });
  }, []);

  return {
    output,
    knobPos,
    handlers: { onPointerDown, onPointerMove, onPointerUp, onPointerCancel },
    reset,
  };
}
