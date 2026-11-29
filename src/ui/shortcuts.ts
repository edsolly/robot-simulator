/** Global keyboard shortcuts. SHORTCUTS is also rendered by the help overlay. */
import { useEffect } from 'react';
import { useSimStore } from '@state';
import type { CameraPreset } from '@state';
import { commands } from './actions';
import { toast, useUiStore } from './uiStore';

export interface ShortcutDoc {
  keys: string[];
  action: string;
  group: 'Playback' | 'Robot' | 'View' | 'Files' | 'General';
}

export const SHORTCUTS: ShortcutDoc[] = [
  { keys: ['Space'], action: 'Play / pause program', group: 'Playback' },
  { keys: ['.'], action: 'Step to next move', group: 'Playback' },
  { keys: [','], action: 'Step to previous move', group: 'Playback' },
  { keys: ['H'], action: 'Go to home pose', group: 'Robot' },
  { keys: ['1', '…', '9'], action: 'Select joint', group: 'Robot' },
  { keys: ['←', '→'], action: 'Jog selected joint (Shift ×10)', group: 'Robot' },
  { keys: ['↑', '↓'], action: 'Jog TCP ±Z in base frame (Shift ×10)', group: 'Robot' },
  { keys: ['W'], action: 'Gizmo: translate', group: 'Robot' },
  { keys: ['E'], action: 'Gizmo: rotate', group: 'Robot' },
  { keys: ['Q'], action: 'Gizmo: off', group: 'Robot' },
  { keys: ['C'], action: 'Open / close the gripper (or toggle suction)', group: 'Robot' },
  { keys: ['F'], action: 'Focus camera on TCP', group: 'View' },
  { keys: ['I'], action: 'Isometric view (also Numpad 5 / 0)', group: 'View' },
  { keys: ['Numpad 1'], action: 'Front view', group: 'View' },
  { keys: ['Numpad 3'], action: 'Side view', group: 'View' },
  { keys: ['Numpad 7'], action: 'Top view', group: 'View' },
  { keys: ['T'], action: 'Toggle joint frames', group: 'View' },
  { keys: ['G'], action: 'Toggle grid', group: 'View' },
  { keys: ['L'], action: 'Toggle TCP trail', group: 'View' },
  { keys: ['P'], action: 'Toggle performance mode', group: 'View' },
  { keys: ['Ctrl', 'S'], action: 'Save scene', group: 'Files' },
  { keys: ['Ctrl', 'O'], action: 'Open scene', group: 'Files' },
  { keys: ['Shift', 'P'], action: 'Save screenshot', group: 'Files' },
  { keys: ['?'], action: 'Show this help', group: 'General' },
  { keys: ['Esc'], action: 'Close dialogs, leave a text field', group: 'General' },
];

const NUMPAD_VIEWS: Record<string, CameraPreset> = {
  Numpad1: 'front',
  Numpad3: 'side',
  Numpad7: 'top',
  Numpad5: 'iso',
  Numpad0: 'iso',
};

function isTyping(target: EventTarget | null): boolean {
  if (!(target instanceof HTMLElement)) return false;
  if (target.isContentEditable) return true;
  if (target instanceof HTMLTextAreaElement || target instanceof HTMLSelectElement) return true;
  if (target instanceof HTMLInputElement) {
    return !['checkbox', 'radio', 'range', 'button', 'submit', 'reset', 'color', 'file'].includes(
      target.type,
    );
  }
  return false;
}

function isActivatable(target: EventTarget | null): boolean {
  return (
    target instanceof HTMLElement &&
    (target instanceof HTMLButtonElement ||
      target instanceof HTMLAnchorElement ||
      target.getAttribute('role') === 'button' ||
      target.getAttribute('role') === 'switch')
  );
}

/** Arrow keys always jog in a fixed frame, without changing the panel's jog frame. */
function jogSelectedJoint(direction: 1 | -1, scale: number) {
  const s = useSimStore.getState();
  s.jog(s.selectedJoint, direction, scale, 'joint');
}

function jogBaseZ(direction: 1 | -1, scale: number) {
  useSimStore.getState().jog(2, direction, scale, 'base');
}

function handleKey(e: KeyboardEvent): boolean {
  const s = useSimStore.getState();
  const ui = useUiStore.getState();
  const mod = e.ctrlKey || e.metaKey;

  if (mod && !e.altKey) {
    const k = e.key.toLowerCase();
    if (k === 's') {
      commands.saveScene();
      return true;
    }
    if (k === 'o') {
      void commands.openScene();
      return true;
    }
    return false;
  }
  if (e.altKey || mod) return false;
  if (isTyping(e.target)) return false;

  if (e.key === 'Escape' && ui.helpOpen) {
    ui.setHelpOpen(false);
    return true;
  }
  if (e.key === '?') {
    ui.setHelpOpen(!ui.helpOpen);
    return true;
  }

  const numpadView = NUMPAD_VIEWS[e.code];
  if (numpadView) {
    s.requestCameraPreset(numpadView);
    return true;
  }

  const scale = e.shiftKey ? 10 : 1;
  switch (e.key) {
    case 'ArrowLeft':
    case 'ArrowRight':
      jogSelectedJoint(e.key === 'ArrowRight' ? 1 : -1, scale);
      return true;
    case 'ArrowUp':
    case 'ArrowDown':
      jogBaseZ(e.key === 'ArrowUp' ? 1 : -1, scale);
      return true;
  }

  if (e.repeat) return false;

  if (e.key === ' ') {
    if (isActivatable(e.target)) return false;
    commands.togglePlay();
    return true;
  }
  if (e.key === '.' || e.key === '>') {
    s.step(1);
    return true;
  }
  if (e.key === ',' || e.key === '<') {
    s.step(-1);
    return true;
  }
  if (/^[1-9]$/.test(e.key)) {
    const i = Number(e.key) - 1;
    if (i < s.robot.joints.length) s.setSelectedJoint(i);
    return true;
  }

  if (e.shiftKey && e.key === 'P') {
    commands.screenshot();
    return true;
  }

  switch (e.key.toLowerCase()) {
    case 'h':
      s.goHome();
      return true;
    case 'w':
      s.setView({ gizmo: 'translate' });
      return true;
    case 'e':
      s.setView({ gizmo: 'rotate' });
      return true;
    case 'q':
      s.setView({ gizmo: 'off' });
      return true;
    case 'c':
      if (!s.robot.gripper) return false;
      if (s.playback.status !== 'stopped') {
        toast.info('Stop playback to operate the gripper');
        return true;
      }
      s.toggleGripper();
      return true;
    case 'f':
      s.requestCameraPreset('tcp');
      return true;
    case 'i':
      s.requestCameraPreset('iso');
      return true;
    case 'p':
      s.setView({ performance: !s.view.performance });
      return true;
    case 't':
      s.setView({ frames: !s.view.frames });
      return true;
    case 'g':
      s.setView({ grid: !s.view.grid });
      return true;
    case 'l':
      s.setView({ trail: !s.view.trail });
      return true;
  }
  return false;
}

/** Installs the global keyboard handler for the lifetime of the calling component. */
export function useKeyboardShortcuts(): void {
  useEffect(() => {
    const onKeyDown = (e: KeyboardEvent) => {
      if (e.defaultPrevented) return;
      if (handleKey(e)) e.preventDefault();
    };
    window.addEventListener('keydown', onKeyDown);
    return () => window.removeEventListener('keydown', onKeyDown);
  }, []);
}
