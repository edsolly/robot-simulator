import { useEffect, useRef } from 'react';
import { IconButton } from './components/controls';
import { SHORTCUTS } from './shortcuts';
import type { ShortcutDoc } from './shortcuts';
import { useUiStore } from './uiStore';

const GROUPS: ShortcutDoc['group'][] = ['Playback', 'Robot', 'View', 'Files', 'General'];

export function HelpOverlay() {
  const open = useUiStore((s) => s.helpOpen);
  const setOpen = useUiStore((s) => s.setHelpOpen);
  const closeRef = useRef<HTMLButtonElement>(null);
  const lastFocus = useRef<Element | null>(null);

  useEffect(() => {
    if (!open) return;
    lastFocus.current = document.activeElement;
    closeRef.current?.focus();
    return () => {
      if (lastFocus.current instanceof HTMLElement) lastFocus.current.focus();
    };
  }, [open]);

  if (!open) return null;
  return (
    <div
      className="overlay"
      onPointerDown={(e) => {
        if (e.target === e.currentTarget) setOpen(false);
      }}
    >
      <div
        className="dialog"
        role="dialog"
        aria-modal="true"
        aria-labelledby="help-title"
        onKeyDown={(e) => {
          if (e.key === 'Escape') {
            e.stopPropagation();
            setOpen(false);
          }
        }}
      >
        <header className="dialog-header">
          <h2 id="help-title">Keyboard shortcuts</h2>
          <IconButton
            ref={closeRef}
            icon="x"
            label="Close help"
            variant="ghost"
            onClick={() => setOpen(false)}
          />
        </header>
        <div className="dialog-body help-grid">
          {GROUPS.map((g) => (
            <section key={g} className="help-group">
              <h3>{g}</h3>
              <dl>
                {SHORTCUTS.filter((s) => s.group === g).map((s) => (
                  <div className="help-row" key={s.action}>
                    <dt>
                      {s.keys.map((k, i) =>
                        k === '…' ? (
                          <span key={i} className="help-ellipsis">
                            –
                          </span>
                        ) : (
                          <kbd key={i}>{k}</kbd>
                        ),
                      )}
                    </dt>
                    <dd>{s.action}</dd>
                  </div>
                ))}
              </dl>
            </section>
          ))}
          <section className="help-group help-tips">
            <h3>Mouse</h3>
            <ul>
              <li>Left-drag to orbit, right-drag to pan, wheel to zoom.</li>
              <li>Drag the TCP gizmo to move the tool; inverse kinematics follows.</li>
              <li>Click a plot to seek the program to that time.</li>
              <li>Drag moves in the Program list by their handle to reorder.</li>
            </ul>
            <p className="muted">
              Units: positions in mm, angles in degrees. Internally everything is SI (m, rad, s);
              the world frame is right-handed with Z up.
            </p>
          </section>
        </div>
      </div>
    </div>
  );
}
