import { useEffect } from 'react';
import type { ReactNode } from 'react';
import { startRosBridge } from '../io';
import { IconButton } from './components/controls';
import { Toaster } from './components/Toaster';
import { TooltipLayer } from './components/TooltipLayer';
import { HelpOverlay } from './HelpOverlay';
import { JointsPanel } from './panels/JointsPanel';
import { ObstaclesPanel } from './panels/ObstaclesPanel';
import { PlotsPanel } from './panels/PlotsPanel';
import { PosePanel } from './panels/PosePanel';
import { ProgramPanel } from './panels/ProgramPanel';
import { RobotPanel } from './panels/RobotPanel';
import { RosPanel } from './panels/RosPanel';
import { ViewPanel } from './panels/ViewPanel';
import { useKeyboardShortcuts } from './shortcuts';
import { TopBar } from './TopBar';
import { useUiStore } from './uiStore';
import './styles/theme.css';
import './styles/ui.css';

/** Owns the ROS bridge lifecycle; renders nothing. */
export function RosBridgeController() {
  useEffect(() => startRosBridge(), []);
  return null;
}

function Dock({ side, children }: { side: 'left' | 'right'; children: ReactNode }) {
  const open = useUiStore((s) => (side === 'left' ? s.leftOpen : s.rightOpen));
  const setOpen = useUiStore((s) => (side === 'left' ? s.setLeftOpen : s.setRightOpen));
  const label = side === 'left' ? 'Robot dock' : 'Program dock';
  return (
    <>
      <aside
        className={`dock dock-${side} ${open ? 'is-open' : ''}`}
        aria-label={label}
        inert={!open}
      >
        <div className="dock-scroll">{children}</div>
      </aside>
      <IconButton
        className={`dock-tab dock-tab-${side} ${open ? 'is-open' : ''}`}
        icon={(side === 'left') === open ? 'chevronLeft' : 'chevronRight'}
        label={open ? `Collapse ${label.toLowerCase()}` : `Expand ${label.toLowerCase()}`}
        onClick={() => setOpen(!open)}
        aria-expanded={open}
      />
    </>
  );
}

function Scrim() {
  const anyOpen = useUiStore((s) => s.leftOpen || s.rightOpen);
  const close = () => {
    const ui = useUiStore.getState();
    ui.setLeftOpen(false);
    ui.setRightOpen(false);
  };
  // Only visible on narrow screens (CSS), where docks overlay the viewport.
  return anyOpen ? <div className="scrim" onClick={close} aria-hidden="true" /> : null;
}

export function AppShell({ viewport }: { viewport: ReactNode }) {
  useKeyboardShortcuts();
  return (
    <div className="app">
      <main className="viewport" aria-label="3D view">
        {viewport}
      </main>
      <TopBar />
      <Scrim />
      <Dock side="left">
        <RobotPanel />
        <JointsPanel />
        <PosePanel />
      </Dock>
      <Dock side="right">
        <ProgramPanel />
        <PlotsPanel />
        <ObstaclesPanel />
        <ViewPanel />
        <RosPanel />
      </Dock>
      <Toaster />
      <HelpOverlay />
      <TooltipLayer />
      <RosBridgeController />
    </div>
  );
}
