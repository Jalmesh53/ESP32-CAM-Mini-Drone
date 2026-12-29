// VirtualJoystick.tsx – instrumentation-grade RC gimbal control
import type { FC } from 'react';
import type { JoystickHandlers } from '../hooks/useJoystick';

interface Props {
  knobPos:     { x: number; y: number };
  xValue:      number;
  yValue:      number;
  topLabel:    string;
  bottomLabel: string;
  leftLabel:   string;
  rightLabel:  string;
  title:       string;
  handlers:    JoystickHandlers;
  isThrottle?: boolean;
}

const VirtualJoystick: FC<Props> = ({
  knobPos, xValue, yValue,
  topLabel, bottomLabel, leftLabel, rightLabel,
  title, handlers, isThrottle = false,
}) => {
  const yLabel   = isThrottle ? 'THR' : 'PTCH';
  const xLabel   = isThrottle ? 'YAW' : 'ROLL';
  const yDisplay = isThrottle
    ? `${Math.round(Math.max(0, yValue) * 100).toString().padStart(3, ' ')}%`
    : (yValue >= 0 ? '+' : '') + yValue.toFixed(2);
  const xDisplay = (xValue >= 0 ? '+' : '') + xValue.toFixed(2);

  const isActive =
    Math.abs(knobPos.x - 0.5) > 0.015 ||
    Math.abs(knobPos.y - 0.5) > 0.015;

  const knobSvgX = knobPos.x * 200;
  const knobSvgY = knobPos.y * 200;

  return (
    <div className="joystick-wrapper">
      {/* Value readouts */}
      <div className="joystick-readouts">
        <span className="joystick-readout">
          <span>{yLabel}</span>
          <strong>{yDisplay}</strong>
        </span>
        <span className="joystick-readout">
          <span>{xLabel}</span>
          <strong>{xDisplay}</strong>
        </span>
      </div>

      {/* Joystick body row */}
      <div className="joystick-outer-row">
        {/* Left axis label */}
        <span className="joystick-dir joystick-dir--v">{leftLabel}</span>

        <div
          className={`joystick-base ${isActive ? 'joystick-base--active' : ''}`}
          onPointerDown={handlers.onPointerDown}
          onPointerMove={handlers.onPointerMove}
          onPointerUp={handlers.onPointerUp}
          onPointerCancel={handlers.onPointerCancel}
          style={{ touchAction: 'none', userSelect: 'none' }}
        >
          {/* Precision instrumentation reticle */}
          <svg
            className="joystick-reticle"
            viewBox="0 0 200 200"
            aria-hidden="true"
          >
            {/* Concentric travel rings */}
            <circle cx="100" cy="100" r="72" fill="none" stroke="rgba(255,255,255,0.07)" strokeWidth="1" />
            <circle cx="100" cy="100" r="40" fill="none" stroke="rgba(255,255,255,0.06)" strokeWidth="1" />

            {/* Axis crosshairs */}
            <line x1="14" y1="100" x2="186" y2="100" stroke="rgba(255,255,255,0.08)" strokeWidth="1" />
            <line x1="100" y1="14" x2="100" y2="186" stroke="rgba(255,255,255,0.08)" strokeWidth="1" />

            {/* Cardinal & diagonal perimeter ticks */}
            <line x1="100" y1="3"   x2="100" y2="11"  stroke="rgba(255,255,255,0.2)" strokeWidth="1.2" />
            <line x1="100" y1="189" x2="100" y2="197" stroke="rgba(255,255,255,0.2)" strokeWidth="1.2" />
            <line x1="3"   y1="100" x2="11"  y2="100" stroke="rgba(255,255,255,0.2)" strokeWidth="1.2" />
            <line x1="189" y1="100" x2="197" y2="100" stroke="rgba(255,255,255,0.2)" strokeWidth="1.2" />

            <line x1="31"  y1="31"  x2="36"  y2="36"  stroke="rgba(255,255,255,0.12)" strokeWidth="1" />
            <line x1="169" y1="31"  x2="164" y2="36"  stroke="rgba(255,255,255,0.12)" strokeWidth="1" />
            <line x1="31"  y1="169" x2="36"  y2="164" stroke="rgba(255,255,255,0.12)" strokeWidth="1" />
            <line x1="169" y1="169" x2="164" y2="164" stroke="rgba(255,255,255,0.12)" strokeWidth="1" />

            {/* Restrained center indicator */}
            <circle cx="100" cy="100" r="6" fill="none" stroke="rgba(255,255,255,0.16)" strokeWidth="1" />
            <circle cx="100" cy="100" r="1.5" fill="rgba(255,255,255,0.28)" />

            {/* Active deflection vector */}
            {isActive && (
              <line
                x1="100"
                y1="100"
                x2={knobSvgX}
                y2={knobSvgY}
                stroke="var(--blue)"
                strokeOpacity="0.55"
                strokeWidth="1.5"
              />
            )}
          </svg>

          {/* Direction labels */}
          <span className="joystick-dir joystick-dir--top">{topLabel}</span>
          <span className="joystick-dir joystick-dir--bottom">{bottomLabel}</span>

          {/* Gimbal stick head */}
          <div
            className="joystick-knob"
            style={{
              left: `${knobPos.x * 100}%`,
              top:  `${knobPos.y * 100}%`,
            }}
          />
        </div>

        {/* Right axis label */}
        <span className="joystick-dir joystick-dir--v">{rightLabel}</span>
      </div>

      <p className="joystick-title">{title}</p>
    </div>
  );
};

export default VirtualJoystick;
