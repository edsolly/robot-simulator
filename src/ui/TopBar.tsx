import { useSimStore } from '@state';
import { commands } from './actions';
import { Icon } from './components/Icon';
import { IconButton } from './components/controls';
import { Menu } from './components/Menu';
import { fmt } from './format';
import { useUiStore } from './uiStore';

function Brand() {
  return (
    <div className="brand">
      <svg className="brand-mark" viewBox="0 0 32 32" width="22" height="22" aria-hidden="true">
        <rect
          x="1"
          y="1"
          width="30"
          height="30"
          rx="8"
          fill="var(--accent-soft)"
          stroke="var(--accent)"
        />
        <path
          d="M9 24h9M13 24v-5l-3-5 6-5 5 4m0 0 3-3"
          fill="none"
          stroke="var(--accent)"
          strokeWidth="2"
          strokeLinecap="round"
          strokeLinejoin="round"
        />
        <circle cx="10" cy="14" r="1.8" fill="var(--accent)" />
      </svg>
      <span className="brand-name">Robot Simulator</span>
    </div>
  );
}

function RobotName() {
  const name = useSimStore((s) => s.robot.name);
  const dof = useSimStore((s) => s.robot.joints.length);
  const builtin = useSimStore((s) => s.robotIsBuiltin);
  return (
    <div className="robot-chip" data-tip={builtin ? 'Built-in robot' : 'Custom robot'}>
      <Icon name="robot" size={14} />
      <span className="robot-chip-name">{name}</span>
      <span className="robot-chip-dof">{dof}-DOF</span>
    </div>
  );
}

function Transport() {
  const status = useSimStore((s) => s.playback.status);
  const hasMoves = useSimStore((s) => s.program.moves.length > 0);
  const stop = useSimStore((s) => s.stop);
  const step = useSimStore((s) => s.step);
  const playing = status === 'playing';
  return (
    <div className="transport-mini" role="group" aria-label="Playback">
      <IconButton
        icon="stepBack"
        label="Previous move"
        tip="Previous move ( , )"
        onClick={() => step(-1)}
        disabled={!hasMoves}
      />
      <IconButton
        icon={playing ? 'pause' : 'play'}
        label={playing ? 'Pause' : 'Play'}
        tip={playing ? 'Pause (Space)' : 'Play program (Space)'}
        variant="primary"
        onClick={commands.togglePlay}
        disabled={!hasMoves}
      />
      <IconButton
        icon="stop"
        label="Stop"
        tip="Stop and rewind"
        onClick={stop}
        disabled={!hasMoves}
      />
      <IconButton
        icon="stepFwd"
        label="Next move"
        tip="Next move ( . )"
        onClick={() => step(1)}
        disabled={!hasMoves}
      />
    </div>
  );
}

function IkChip() {
  const ok = useSimStore((s) => s.ikStatus.ok);
  return (
    <span
      className={`chip ${ok ? 'chip-ok' : 'chip-danger'}`}
      data-tip={
        ok
          ? 'Last IK request converged'
          : 'Last IK request failed — target unreachable or out of limits'
      }
      role="status"
    >
      <Icon name={ok ? 'check' : 'x'} size={12} />
      IK {ok ? 'OK' : 'fail'}
    </span>
  );
}

function SingularityChip() {
  const near = useSimStore((s) => s.analysis.singularity.near);
  const kind = useSimStore((s) => s.analysis.singularity.kind);
  // Quantised so the chip re-renders only when the displayed percentage changes.
  const severity = useSimStore((s) => Math.round(s.analysis.singularity.severity * 20) / 20);
  const tone = !near ? 'chip-ok' : severity >= 0.7 ? 'chip-danger' : 'chip-warn';
  const label = near
    ? `${kind === 'none' || kind === 'unknown' ? 'Near' : kind[0]!.toUpperCase() + kind.slice(1)} singularity`
    : 'Well-conditioned';
  return (
    <span
      className={`chip ${tone}`}
      role="status"
      data-tip={`Singularity severity ${fmt(severity * 100, 0)}% (0% = well-conditioned, 100% = singular)`}
    >
      <Icon name={near ? 'warning' : 'check'} size={12} />
      <span className="chip-text">{label}</span>
      <span className="chip-meter" aria-hidden="true">
        <span style={{ width: `${Math.max(4, severity * 100)}%` }} />
      </span>
    </span>
  );
}

function CollisionChip() {
  const colliding = useSimStore((s) => s.collision.colliding);
  return (
    <span
      className={`chip ${colliding ? 'chip-danger chip-pulse' : 'chip-ok'}`}
      role="status"
      data-tip={colliding ? 'Robot is in collision (self or obstacle)' : 'No collisions'}
    >
      <Icon name={colliding ? 'alert' : 'check'} size={12} />
      <span className="chip-text">{colliding ? 'Collision' : 'Clear'}</span>
    </span>
  );
}

function RosChip() {
  const status = useSimStore((s) => s.ros.status);
  if (status === 'off') return null;
  const tone =
    status === 'connected' ? 'chip-ok' : status === 'error' ? 'chip-danger' : 'chip-warn';
  return (
    <span className={`chip ${tone}`} role="status" data-tip={`ROS bridge: ${status}`}>
      <Icon name="network" size={12} />
      <span className="chip-text">ROS</span>
    </span>
  );
}

export function TopBar() {
  const leftOpen = useUiStore((s) => s.leftOpen);
  const rightOpen = useUiStore((s) => s.rightOpen);
  const setLeftOpen = useUiStore((s) => s.setLeftOpen);
  const setRightOpen = useUiStore((s) => s.setRightOpen);
  const setHelpOpen = useUiStore((s) => s.setHelpOpen);

  return (
    <header className="topbar">
      <div className="topbar-left">
        <IconButton
          icon="sliders"
          label={leftOpen ? 'Hide robot dock' : 'Show robot dock'}
          active={leftOpen}
          variant="ghost"
          onClick={() => setLeftOpen(!leftOpen)}
          aria-pressed={leftOpen}
        />
        <Brand />
        <span className="topbar-divider" aria-hidden="true" />
        <RobotName />
        <Menu
          label="File"
          icon="file"
          entries={[
            {
              label: 'Open scene…',
              icon: 'folder',
              shortcut: 'Ctrl+O',
              onSelect: () => void commands.openScene(),
            },
            {
              label: 'Save scene',
              icon: 'download',
              shortcut: 'Ctrl+S',
              onSelect: commands.saveScene,
            },
            { kind: 'separator' },
            { label: 'Open program…', icon: 'folder', onSelect: () => void commands.openProgram() },
            { label: 'Save program', icon: 'download', onSelect: commands.saveProgram },
            { label: 'Export trajectory CSV', icon: 'chart', onSelect: commands.exportCSV },
            { kind: 'separator' },
            {
              label: 'Save screenshot',
              icon: 'camera',
              shortcut: 'Shift+P',
              onSelect: commands.screenshot,
            },
          ]}
        />
      </div>

      <div className="topbar-center">
        <Transport />
      </div>

      <div className="topbar-right">
        <div className="chips" aria-label="Status">
          <IkChip />
          <SingularityChip />
          <CollisionChip />
          <RosChip />
        </div>
        <IconButton
          icon="camera"
          label="Save screenshot"
          tip="Save screenshot (Shift+P)"
          variant="ghost"
          onClick={commands.screenshot}
        />
        <IconButton
          icon="help"
          label="Keyboard shortcuts and help"
          tip="Help (?)"
          variant="ghost"
          onClick={() => setHelpOpen(true)}
        />
        <IconButton
          icon="list"
          label={rightOpen ? 'Hide program dock' : 'Show program dock'}
          active={rightOpen}
          variant="ghost"
          onClick={() => setRightOpen(!rightOpen)}
          aria-pressed={rightOpen}
        />
      </div>
    </header>
  );
}
