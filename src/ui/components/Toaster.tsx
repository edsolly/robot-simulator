import { useUiStore } from '../uiStore';
import type { ToastKind } from '../uiStore';
import { Icon } from './Icon';
import type { IconName } from './Icon';

const ICONS: Record<ToastKind, IconName> = {
  info: 'alert',
  success: 'check',
  warning: 'warning',
  error: 'alert',
};

export function Toaster() {
  const toasts = useUiStore((s) => s.toasts);
  const dismiss = useUiStore((s) => s.dismissToast);
  return (
    <div className="toaster" role="region" aria-label="Notifications" aria-live="polite">
      {toasts.map((t) => (
        <div
          key={t.id}
          className={`toast toast-${t.kind}`}
          role={t.kind === 'error' ? 'alert' : 'status'}
        >
          <Icon name={ICONS[t.kind]} size={16} className="toast-icon" />
          <div className="toast-text">
            <div className="toast-message">{t.message}</div>
            {t.detail && <div className="toast-detail">{t.detail}</div>}
          </div>
          <button
            type="button"
            className="toast-close"
            aria-label="Dismiss notification"
            onClick={() => dismiss(t.id)}
          >
            <Icon name="x" size={13} />
          </button>
        </div>
      ))}
    </div>
  );
}
