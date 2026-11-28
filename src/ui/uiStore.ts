/**
 * UI-only state (dock and panel visibility, overlays, toasts). Kept separate
 * from the simulation store; layout preferences persist in localStorage.
 */
import { create } from 'zustand';

export type ToastKind = 'info' | 'success' | 'warning' | 'error';

export interface Toast {
  id: number;
  kind: ToastKind;
  message: string;
  detail?: string;
}

interface Layout {
  leftOpen: boolean;
  rightOpen: boolean;
  panels: Record<string, boolean>;
}

export interface UiState extends Layout {
  helpOpen: boolean;
  toasts: Toast[];
  setLeftOpen: (open: boolean) => void;
  setRightOpen: (open: boolean) => void;
  togglePanel: (id: string, fallback: boolean) => void;
  setHelpOpen: (open: boolean) => void;
  pushToast: (kind: ToastKind, message: string, detail?: string) => void;
  dismissToast: (id: number) => void;
}

const STORAGE_KEY = 'robot-sim.ui.v1';
export const NARROW_QUERY = '(max-width: 960px)';

export const isNarrow = (): boolean =>
  typeof window !== 'undefined' && window.matchMedia(NARROW_QUERY).matches;

function loadLayout(): Layout {
  const narrow = isNarrow();
  const fallback: Layout = { leftOpen: !narrow, rightOpen: !narrow, panels: {} };
  try {
    const raw = window.localStorage.getItem(STORAGE_KEY);
    if (!raw) return fallback;
    const parsed = JSON.parse(raw) as Partial<Layout>;
    const panels: Record<string, boolean> = {};
    if (parsed.panels && typeof parsed.panels === 'object') {
      for (const [k, v] of Object.entries(parsed.panels)) {
        if (typeof v === 'boolean') panels[k] = v;
      }
    }
    return {
      // Narrow screens always start with the docks closed so the 3D view is visible.
      leftOpen: narrow ? false : parsed.leftOpen !== false,
      rightOpen: narrow ? false : parsed.rightOpen !== false,
      panels,
    };
  } catch {
    return fallback;
  }
}

function saveLayout(layout: Layout): void {
  try {
    window.localStorage.setItem(STORAGE_KEY, JSON.stringify(layout));
  } catch {
    // Storage may be unavailable (private mode); layout simply isn't remembered.
  }
}

let toastId = 0;
const TOAST_MS: Record<ToastKind, number> = {
  info: 3500,
  success: 3000,
  warning: 6000,
  error: 8000,
};

export const useUiStore = create<UiState>()((set, get) => {
  const persist = () => {
    const { leftOpen, rightOpen, panels } = get();
    saveLayout({ leftOpen, rightOpen, panels });
  };
  return {
    ...loadLayout(),
    helpOpen: false,
    toasts: [],
    setLeftOpen: (leftOpen) => {
      // On narrow screens the docks overlay the view, so only one is open at a time.
      set(leftOpen && isNarrow() ? { leftOpen, rightOpen: false } : { leftOpen });
      persist();
    },
    setRightOpen: (rightOpen) => {
      set(rightOpen && isNarrow() ? { rightOpen, leftOpen: false } : { rightOpen });
      persist();
    },
    togglePanel: (id, fallback) => {
      const current = get().panels[id] ?? fallback;
      set({ panels: { ...get().panels, [id]: !current } });
      persist();
    },
    setHelpOpen: (helpOpen) => set({ helpOpen }),
    pushToast: (kind, message, detail) => {
      const id = ++toastId;
      set({ toasts: [...get().toasts.slice(-4), { id, kind, message, detail }] });
      window.setTimeout(() => get().dismissToast(id), TOAST_MS[kind]);
    },
    dismissToast: (id) => set({ toasts: get().toasts.filter((t) => t.id !== id) }),
  };
});

const errorText = (err: unknown) => (err instanceof Error ? err.message : String(err));

/** Imperative toast helpers usable from event handlers. */
export const toast = {
  info: (message: string, detail?: string) =>
    useUiStore.getState().pushToast('info', message, detail),
  success: (message: string, detail?: string) =>
    useUiStore.getState().pushToast('success', message, detail),
  warning: (message: string, detail?: string) =>
    useUiStore.getState().pushToast('warning', message, detail),
  error: (message: string, detail?: string) =>
    useUiStore.getState().pushToast('error', message, detail),
  /** Shows an error toast for a thrown value. */
  fromError: (err: unknown, prefix?: string) =>
    useUiStore
      .getState()
      .pushToast('error', prefix ?? errorText(err), prefix ? errorText(err) : undefined),
};
