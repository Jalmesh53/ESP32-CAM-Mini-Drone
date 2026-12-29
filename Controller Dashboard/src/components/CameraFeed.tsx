// CameraFeed.tsx – clean video frame with restrained status overlays
import { type FC, useState, useRef, useCallback } from 'react';
import { Video, VideoOff, RefreshCw, Play } from 'lucide-react';

interface Props {
  streamUrl:    string;
  isSimulation: boolean;
}

const CameraFeed: FC<Props> = ({ streamUrl, isSimulation }) => {
  const [streaming, setStreaming] = useState(false);
  const [error,     setError]     = useState(false);
  const [started,   setStarted]   = useState(false);
  const imgRef = useRef<HTMLImageElement>(null);

  const startStream = useCallback(() => {
    if (isSimulation) return;
    setError(false);
    setStarted(true);
    setStreaming(false);
    if (imgRef.current) {
      imgRef.current.src = `${streamUrl}?t=${Date.now()}`;
    }
  }, [streamUrl, isSimulation]);

  const stopStream = useCallback(() => {
    if (imgRef.current) imgRef.current.src = '';
    setStarted(false);
    setStreaming(false);
    setError(false);
  }, []);

  return (
    <div className="camera-container">
      {/* MJPEG image (hidden in sim mode) */}
      {!isSimulation && (
        <img
          ref={imgRef}
          className="camera-stream"
          style={{ display: streaming ? 'block' : 'none' }}
          onLoad={() => setStreaming(true)}
          onError={() => { setStreaming(false); setError(true); }}
          alt="Camera stream"
          crossOrigin="anonymous"
        />
      )}

      {/* Overlay */}
      {(!streaming || isSimulation) && (
        <div className="camera-overlay">
          {isSimulation ? (
            <>
              <VideoOff size={28} className="camera-overlay__icon" />
              <p className="camera-overlay__text">Simulation Mode</p>
              <p className="camera-overlay__sub">Camera feed inactive</p>
            </>
          ) : error ? (
            <>
              <VideoOff size={28} className="camera-overlay__icon camera-overlay__icon--error" />
              <p className="camera-overlay__text">Stream Unavailable</p>
              <p className="camera-overlay__sub">{streamUrl}</p>
              <button className="btn btn--secondary camera-overlay__btn" onClick={startStream}>
                <RefreshCw size={13} /> Reconnect
              </button>
            </>
          ) : !started ? (
            <>
              <Video size={28} className="camera-overlay__icon" />
              <p className="camera-overlay__text">Camera Ready</p>
              <p className="camera-overlay__sub">{streamUrl}</p>
              <button className="btn btn--primary camera-overlay__btn" onClick={startStream}>
                <Play size={13} /> Start Stream
              </button>
            </>
          ) : (
            <>
              <div className="spinner" />
              <p className="camera-overlay__text">Connecting to stream…</p>
            </>
          )}
        </div>
      )}

      {/* Live indicator */}
      {streaming && (
        <div className="camera-rec">
          <span className="camera-rec__dot" />
          LIVE
        </div>
      )}

      {/* Stop button when streaming */}
      {!isSimulation && streaming && (
        <div className="camera-controls">
          <button
            className="icon-btn camera-controls__btn"
            onClick={stopStream}
            title="Stop stream"
            aria-label="Stop stream"
          >
            <VideoOff size={14} />
          </button>
        </div>
      )}
    </div>
  );
};

export default CameraFeed;
