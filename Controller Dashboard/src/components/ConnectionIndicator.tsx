// ConnectionIndicator.tsx
import type { FC } from 'react';

interface Props {
  status: string;
  label: string;
}

const COLOR: Record<string, string> = {
  connected:    'var(--green)',
  connecting:   'var(--amber)',
  disconnected: 'var(--red)',
  error:        'var(--red)',
};

const ConnectionIndicator: FC<Props> = ({ status, label }) => {
  const color = COLOR[status] ?? 'var(--text-muted)';
  const isPulse = status === 'connecting';

  return (
    <span className="conn-indicator">
      <span
        className={`conn-dot ${isPulse ? 'conn-dot--pulse' : ''}`}
        style={{ backgroundColor: color }}
      />
      <span className="conn-label">
        {label}
      </span>
    </span>
  );
};

export default ConnectionIndicator;
