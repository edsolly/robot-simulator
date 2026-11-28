/** Accessible dropdown menu: click or Enter to open, arrows to move, Escape to close. */
import { useEffect, useRef, useState } from 'react';
import type { KeyboardEvent } from 'react';
import { Icon } from './Icon';
import type { IconName } from './Icon';

export type MenuEntry =
  | {
      kind?: 'item';
      label: string;
      icon?: IconName;
      shortcut?: string;
      onSelect: () => void;
      disabled?: boolean;
    }
  | { kind: 'separator' };

export function Menu({
  label,
  icon,
  entries,
  align = 'left',
}: {
  label: string;
  icon?: IconName;
  entries: MenuEntry[];
  align?: 'left' | 'right';
}) {
  const [open, setOpen] = useState(false);
  const root = useRef<HTMLDivElement>(null);
  const list = useRef<HTMLDivElement>(null);
  const button = useRef<HTMLButtonElement>(null);

  useEffect(() => {
    if (!open) return;
    const onDown = (e: PointerEvent) => {
      if (!root.current?.contains(e.target as Node)) setOpen(false);
    };
    document.addEventListener('pointerdown', onDown);
    const first = list.current?.querySelector<HTMLButtonElement>(
      '[role="menuitem"]:not(:disabled)',
    );
    first?.focus();
    return () => document.removeEventListener('pointerdown', onDown);
  }, [open]);

  const items = () =>
    Array.from(
      list.current?.querySelectorAll<HTMLButtonElement>('[role="menuitem"]:not(:disabled)') ?? [],
    );

  const onKeyDown = (e: KeyboardEvent) => {
    if (e.key === 'Escape') {
      e.stopPropagation();
      setOpen(false);
      button.current?.focus();
      return;
    }
    if (e.key === 'ArrowDown' || e.key === 'ArrowUp') {
      e.preventDefault();
      const all = items();
      const i = all.indexOf(document.activeElement as HTMLButtonElement);
      const next = e.key === 'ArrowDown' ? (i + 1) % all.length : (i - 1 + all.length) % all.length;
      all[next]?.focus();
    }
  };

  return (
    <div className="menu" ref={root} onKeyDown={onKeyDown}>
      <button
        ref={button}
        type="button"
        className={`btn btn-ghost btn-md ${open ? 'is-active' : ''}`}
        aria-haspopup="menu"
        aria-expanded={open}
        onClick={() => setOpen((o) => !o)}
      >
        {icon && <Icon name={icon} size={15} />}
        <span>{label}</span>
        <Icon name="chevronDown" size={12} />
      </button>
      {open && (
        <div className={`menu-list menu-${align}`} role="menu" aria-label={label} ref={list}>
          {entries.map((entry, i) =>
            entry.kind === 'separator' ? (
              <div key={`sep-${i}`} className="menu-sep" role="separator" />
            ) : (
              <button
                key={entry.label}
                type="button"
                role="menuitem"
                className="menu-item"
                disabled={entry.disabled}
                onClick={() => {
                  setOpen(false);
                  entry.onSelect();
                }}
              >
                <span className="menu-item-icon">
                  {entry.icon && <Icon name={entry.icon} size={14} />}
                </span>
                <span className="menu-item-label">{entry.label}</span>
                {entry.shortcut && <kbd>{entry.shortcut}</kbd>}
              </button>
            ),
          )}
        </div>
      )}
    </div>
  );
}
