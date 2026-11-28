/** Collapsible panels and sub-sections whose open state persists in the UI store. */
import { useId } from 'react';
import type { ReactNode } from 'react';
import { useUiStore } from '../uiStore';
import { Icon } from './Icon';
import type { IconName } from './Icon';

function usePanelOpen(id: string, defaultOpen: boolean): [boolean, () => void] {
  const open = useUiStore((s) => s.panels[id] ?? defaultOpen);
  const toggle = useUiStore((s) => s.togglePanel);
  return [open, () => toggle(id, defaultOpen)];
}

/** Animated height collapse using the grid-rows technique (no measuring). */
export function Collapse({
  open,
  children,
  id,
}: {
  open: boolean;
  children: ReactNode;
  id?: string;
}) {
  return (
    <div id={id} className={`collapse ${open ? 'is-open' : ''}`} inert={!open}>
      <div className="collapse-inner">{children}</div>
    </div>
  );
}

export function Panel({
  id,
  title,
  icon,
  defaultOpen = true,
  actions,
  badge,
  children,
}: {
  id: string;
  title: string;
  icon: IconName;
  defaultOpen?: boolean;
  /** Extra header controls (rendered outside the toggle button). */
  actions?: ReactNode;
  /** Small status element shown next to the title. */
  badge?: ReactNode;
  children: ReactNode;
}) {
  const [open, toggle] = usePanelOpen(id, defaultOpen);
  const bodyId = useId();
  return (
    <section className={`panel ${open ? 'is-open' : ''}`} aria-label={title}>
      <header className="panel-header">
        <button
          type="button"
          className="panel-toggle"
          aria-expanded={open}
          aria-controls={bodyId}
          onClick={toggle}
        >
          <Icon name="chevronDown" size={14} className="panel-chevron" />
          <Icon name={icon} size={15} className="panel-icon" />
          <span className="panel-title">{title}</span>
          {badge}
        </button>
        {actions && <div className="panel-actions">{actions}</div>}
      </header>
      <Collapse open={open} id={bodyId}>
        <div className="panel-body">{children}</div>
      </Collapse>
    </section>
  );
}

export function SubSection({
  id,
  title,
  defaultOpen = false,
  children,
  aside,
}: {
  id: string;
  title: string;
  defaultOpen?: boolean;
  children: ReactNode;
  aside?: ReactNode;
}) {
  const [open, toggle] = usePanelOpen(id, defaultOpen);
  const bodyId = useId();
  return (
    <div className={`subsection ${open ? 'is-open' : ''}`}>
      <div className="subsection-header">
        <button
          type="button"
          className="subsection-toggle"
          aria-expanded={open}
          aria-controls={bodyId}
          onClick={toggle}
        >
          <Icon name="chevronDown" size={12} className="panel-chevron" />
          <span>{title}</span>
        </button>
        {aside}
      </div>
      <Collapse open={open} id={bodyId}>
        <div className="subsection-body">{children}</div>
      </Collapse>
    </div>
  );
}

/** Non-collapsible labelled group inside a panel. */
export function Group({
  title,
  aside,
  children,
}: {
  title?: string;
  aside?: ReactNode;
  children: ReactNode;
}) {
  return (
    <div className="group">
      {(title || aside) && (
        <div className="group-header">
          {title && <span className="group-title">{title}</span>}
          {aside}
        </div>
      )}
      {children}
    </div>
  );
}
