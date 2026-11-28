/** Button that fires once on press and then repeats while held (pointer or keyboard). */
import { useEffect, useRef } from 'react';
import type { ReactNode } from 'react';

const INITIAL_DELAY_MS = 320;
const REPEAT_MS = 50;

export function HoldButton({
  onFire,
  label,
  tip,
  className,
  disabled,
  children,
}: {
  onFire: () => void;
  label: string;
  tip?: string;
  className?: string;
  disabled?: boolean;
  children: ReactNode;
}) {
  const fireRef = useRef(onFire);
  const timers = useRef<{ delay?: number; repeat?: number }>({});
  const activeRef = useRef(false);

  useEffect(() => {
    fireRef.current = onFire;
  }, [onFire]);

  const stop = () => {
    activeRef.current = false;
    window.clearTimeout(timers.current.delay);
    window.clearInterval(timers.current.repeat);
    timers.current = {};
  };

  const start = () => {
    if (activeRef.current) return;
    activeRef.current = true;
    fireRef.current();
    timers.current.delay = window.setTimeout(() => {
      timers.current.repeat = window.setInterval(() => fireRef.current(), REPEAT_MS);
    }, INITIAL_DELAY_MS);
  };

  useEffect(() => stop, []);

  return (
    <button
      type="button"
      className={`btn btn-default btn-md hold-btn ${className ?? ''}`}
      aria-label={label}
      data-tip={tip ?? label}
      disabled={disabled}
      onPointerDown={(e) => {
        if (e.button !== 0) return;
        e.currentTarget.setPointerCapture(e.pointerId);
        start();
      }}
      onPointerUp={stop}
      onPointerCancel={stop}
      onLostPointerCapture={stop}
      onKeyDown={(e) => {
        if ((e.key === ' ' || e.key === 'Enter') && !e.repeat) {
          e.preventDefault();
          start();
        }
      }}
      onKeyUp={(e) => {
        if (e.key === ' ' || e.key === 'Enter') stop();
      }}
      onBlur={stop}
      onContextMenu={(e) => e.preventDefault()}
    >
      {children}
    </button>
  );
}
