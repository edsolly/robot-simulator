import { memo, useEffect, useRef, useState } from 'react';
import type { CSSProperties } from 'react';
import type { GripperCommand, JointProfile, Move, MoveType, PlanIssue } from '@core';
import { useSimStore } from '@state';
import type { SimState } from '@state';
import { commands } from '../actions';
import { Icon } from '../components/Icon';
import type { IconName } from '../components/Icon';
import {
  Badge,
  Button,
  IconButton,
  NumberField,
  Segmented,
  Select,
  TextField,
} from '../components/controls';
import { Group, Panel } from '../components/Panel';
import { fmt, M2MM, MM2M } from '../format';
import { gripperLabels } from '../gripper';
import type { GripperLabels } from '../gripper';

const MOVE_ICON: Record<MoveType, IconName> = {
  joint: 'moveJoint',
  linear: 'moveLinear',
  circular: 'moveCircular',
  wait: 'clock',
  gripper: 'claw',
};

const MOVE_NAME: Record<MoveType, string> = {
  joint: 'PTP',
  linear: 'LIN',
  circular: 'CIRC',
  wait: 'WAIT',
  gripper: 'GRIP',
};

function moveSummary(m: Move, labels: GripperLabels): string {
  switch (m.type) {
    case 'joint':
      return `${m.profile} · ${fmt(m.speed * 100, 0)}%`;
    case 'linear':
    case 'circular':
      return `${fmt(m.speed * M2MM, 0)} mm/s`;
    case 'wait':
      return `${fmt(m.duration, 2)} s`;
    case 'gripper':
      return `${m.action === 'open' ? labels.open : labels.close} · ${fmt(m.duration, 1)} s`;
  }
}

/** Id of the move whose segment contains the playhead (primitive, so cheap to subscribe to). */
function activeMoveId(s: SimState): string | null {
  const traj = s.plan?.trajectory;
  if (!traj || s.playback.status === 'stopped') return null;
  const t = s.playback.time;
  for (const seg of traj.segments) {
    const end = traj.t[seg.endIndex] ?? traj.duration;
    if (t <= end + 1e-9) return seg.moveId;
  }
  return null;
}

function useSegmentDuration(moveId: string): number | null {
  return useSimStore((s) => {
    const traj = s.plan?.trajectory;
    const seg = traj?.segments.find((g) => g.moveId === moveId);
    if (!traj || !seg) return null;
    return (traj.t[seg.endIndex] ?? 0) - (traj.t[seg.startIndex] ?? 0);
  });
}

function MoveEditor({ move, index, count }: { move: Move; index: number; count: number }) {
  const updateMove = useSimStore((s) => s.updateMove);
  const touchUp = useSimStore((s) => s.touchUpMove);
  const labels = gripperLabels(useSimStore((s) => s.robot.gripper?.kind));
  const removeMove = useSimStore((s) => s.removeMove);
  const reorder = useSimStore((s) => s.reorderMove);
  const setQ = useSimStore((s) => s.setQ);
  const playing = useSimStore((s) => s.playback.status === 'playing');

  return (
    <div className="move-editor" onClick={(e) => e.stopPropagation()}>
      <div className="move-editor-grid">
        <label className="field-label">Label</label>
        <TextField
          label="Move label"
          value={move.label ?? ''}
          placeholder={`${MOVE_NAME[move.type]} ${index + 1}`}
          onCommit={(v) => updateMove(move.id, { label: v.trim() || undefined })}
        />
        {move.type === 'joint' && (
          <>
            <label className="field-label">Profile</label>
            <Select<JointProfile>
              label="Velocity profile"
              value={move.profile}
              onChange={(profile) => updateMove(move.id, { profile })}
              options={[
                { value: 'quintic', label: 'Quintic (smooth jerk)' },
                { value: 'cubic', label: 'Cubic' },
                { value: 'trapezoidal', label: 'Trapezoidal (LSPB)' },
              ]}
            />
            <label className="field-label">Speed</label>
            <NumberField
              label="Joint speed (percent of limits)"
              value={move.speed * 100}
              unit="%"
              min={1}
              max={100}
              step={5}
              digits={0}
              onCommit={(v) => updateMove(move.id, { speed: v / 100 })}
            />
          </>
        )}
        {(move.type === 'linear' || move.type === 'circular') && (
          <>
            <label className="field-label">Speed</label>
            <NumberField
              label="TCP speed (mm/s)"
              value={move.speed * M2MM}
              unit="mm/s"
              min={1}
              max={5000}
              step={10}
              digits={0}
              onCommit={(v) => updateMove(move.id, { speed: v * MM2M })}
            />
            <label className="field-label">Accel</label>
            <NumberField
              label="TCP acceleration (mm/s²)"
              value={move.acceleration * M2MM}
              unit="mm/s²"
              min={10}
              max={50000}
              step={100}
              digits={0}
              onCommit={(v) => updateMove(move.id, { acceleration: v * MM2M })}
            />
          </>
        )}
        {move.type === 'wait' && (
          <>
            <label className="field-label">Duration</label>
            <NumberField
              label="Wait duration (seconds)"
              value={move.duration}
              unit="s"
              min={0}
              max={600}
              step={0.1}
              digits={2}
              onCommit={(v) => updateMove(move.id, { duration: v })}
            />
          </>
        )}
        {move.type === 'gripper' && (
          <>
            <label className="field-label">Action</label>
            <Segmented<GripperCommand>
              label="Gripper action"
              size="sm"
              value={move.action}
              onChange={(action) => updateMove(move.id, { action })}
              options={[
                { value: 'open', label: labels.open, tip: labels.openHint },
                { value: 'close', label: labels.close, tip: labels.closeHint },
              ]}
            />
            <label className="field-label">Duration</label>
            <NumberField
              label="Gripper move duration (seconds)"
              tip="Extended automatically if shorter than the gripper stroke time"
              value={move.duration}
              unit="s"
              min={0}
              max={60}
              step={0.1}
              digits={2}
              onCommit={(v) => updateMove(move.id, { duration: v })}
            />
          </>
        )}
      </div>
      <div className="row wrap">
        {move.type !== 'wait' && move.type !== 'gripper' && (
          <>
            <Button
              size="sm"
              icon="touchUp"
              disabled={playing}
              onClick={() => touchUp(move.id, 'target')}
              tip="Re-teach the target from the current robot pose"
            >
              Touch up
            </Button>
            {move.type === 'circular' && (
              <Button
                size="sm"
                icon="touchUp"
                disabled={playing}
                onClick={() => touchUp(move.id, 'via')}
                tip="Re-teach the via point from the current pose"
              >
                Touch up via
              </Button>
            )}
            <Button
              size="sm"
              icon="goTo"
              disabled={playing}
              onClick={() => setQ([...move.target.q])}
              tip="Move the robot to this target"
            >
              Go to
            </Button>
          </>
        )}
        <span className="grow" />
        <IconButton
          icon="arrowUp"
          size="sm"
          variant="ghost"
          label="Move up"
          disabled={index === 0}
          onClick={() => reorder(index, index - 1)}
        />
        <IconButton
          icon="arrowDown"
          size="sm"
          variant="ghost"
          label="Move down"
          disabled={index === count - 1}
          onClick={() => reorder(index, index + 1)}
        />
        <IconButton
          icon="trash"
          size="sm"
          variant="danger"
          label="Delete move"
          onClick={() => removeMove(move.id)}
        />
      </div>
    </div>
  );
}

interface MoveRowProps {
  move: Move;
  index: number;
  count: number;
  selected: boolean;
  active: boolean;
  issue: PlanIssue['severity'] | null;
  onDragStart: (index: number) => void;
  onDropAt: (index: number) => void;
  dragOver: boolean;
  onDragOverRow: (index: number | null) => void;
}

const MoveRow = memo(function MoveRow({
  move,
  index,
  count,
  selected,
  active,
  issue,
  onDragStart,
  onDropAt,
  dragOver,
  onDragOverRow,
}: MoveRowProps) {
  const select = useSimStore((s) => s.selectMove);
  const duration = useSegmentDuration(move.id);
  const labels = gripperLabels(useSimStore((s) => s.robot.gripper?.kind));
  return (
    <li
      className={`move ${selected ? 'is-selected' : ''} ${active ? 'is-active' : ''} ${dragOver ? 'is-dragover' : ''}`}
      onDragOver={(e) => {
        e.preventDefault();
        onDragOverRow(index);
      }}
      onDragLeave={() => onDragOverRow(null)}
      onDrop={(e) => {
        e.preventDefault();
        onDropAt(index);
      }}
    >
      <div className="move-row">
        <span
          className="move-grip"
          draggable
          aria-hidden="true"
          onDragStart={(e) => {
            e.dataTransfer.effectAllowed = 'move';
            e.dataTransfer.setData('text/plain', String(index));
            onDragStart(index);
          }}
          data-tip="Drag to reorder"
        >
          <Icon name="grip" size={14} />
        </span>
        <button
          type="button"
          className="move-main"
          aria-expanded={selected}
          onClick={() => select(selected ? null : move.id)}
        >
          <span className="move-index mono">{index + 1}</span>
          <span className={`move-type move-type-${move.type}`}>
            <Icon name={MOVE_ICON[move.type]} size={13} />
            {MOVE_NAME[move.type]}
          </span>
          <span className="move-label">{move.label ?? `${MOVE_NAME[move.type]} ${index + 1}`}</span>
          <span className="move-params mono">{moveSummary(move, labels)}</span>
          {duration !== null && <span className="move-dur mono">{fmt(duration, 2)}s</span>}
          {issue && (
            <Icon
              name={issue === 'error' ? 'alert' : 'warning'}
              size={13}
              className={`issue-${issue}`}
            />
          )}
        </button>
      </div>
      {selected && <MoveEditor move={move} index={index} count={count} />}
    </li>
  );
});

function MoveList() {
  const moves = useSimStore((s) => s.program.moves);
  const selectedId = useSimStore((s) => s.selectedMoveId);
  const activeId = useSimStore(activeMoveId);
  const issues = useSimStore((s) => s.plan?.issues);
  const reorder = useSimStore((s) => s.reorderMove);
  const dragFrom = useRef<number | null>(null);
  const [dragOver, setDragOver] = useState<number | null>(null);

  const issueFor = (id: string): PlanIssue['severity'] | null => {
    const list = issues?.filter((i) => i.moveId === id) ?? [];
    if (list.some((i) => i.severity === 'error')) return 'error';
    return list.length > 0 ? 'warning' : null;
  };

  if (moves.length === 0) {
    return (
      <div className="empty">
        <Icon name="flag" size={18} />
        <div>No moves yet.</div>
        <div className="muted small">
          Pose the robot, then add a move to teach the current position.
        </div>
      </div>
    );
  }
  return (
    <ol className="move-list" aria-label="Program moves">
      {moves.map((m, i) => (
        <MoveRow
          key={m.id}
          move={m}
          index={i}
          count={moves.length}
          selected={m.id === selectedId}
          active={m.id === activeId}
          issue={issueFor(m.id)}
          dragOver={dragOver === i}
          onDragOverRow={setDragOver}
          onDragStart={(idx) => {
            dragFrom.current = idx;
          }}
          onDropAt={(to) => {
            const from = dragFrom.current;
            dragFrom.current = null;
            setDragOver(null);
            if (from !== null && from !== to) reorder(from, to);
          }}
        />
      ))}
    </ol>
  );
}

/** Scrub bar + time readout updated imperatively from a store subscription. */
function Scrubber() {
  const duration = useSimStore((s) => s.plan?.trajectory?.duration ?? 0);
  const seek = useSimStore((s) => s.seek);
  const rangeRef = useRef<HTMLInputElement>(null);
  const timeRef = useRef<HTMLSpanElement>(null);

  useEffect(() => {
    const update = (time: number) => {
      const pct = duration > 0 ? (time / duration) * 100 : 0;
      if (rangeRef.current) {
        rangeRef.current.value = String(time);
        rangeRef.current.style.setProperty('--pct', `${pct}%`);
      }
      if (timeRef.current) timeRef.current.textContent = fmt(time, 2);
    };
    update(useSimStore.getState().playback.time);
    let last = -1;
    return useSimStore.subscribe((s) => {
      const t = s.playback.time;
      if (t !== last) {
        last = t;
        update(t);
      }
    });
  }, [duration]);

  return (
    <div className="scrubber">
      <span className="scrub-time mono" aria-live="off">
        <span ref={timeRef}>0.00</span>
        <span className="muted"> / {fmt(duration, 2)} s</span>
      </span>
      <input
        ref={rangeRef}
        type="range"
        className="slider"
        aria-label="Playback position (seconds)"
        min={0}
        max={duration || 1}
        step={0.01}
        defaultValue={0}
        disabled={duration <= 0}
        style={{ '--pct': '0%' } as CSSProperties}
        onChange={(e) => seek(Number(e.target.value))}
      />
    </div>
  );
}

function TransportBar() {
  const status = useSimStore((s) => s.playback.status);
  const speed = useSimStore((s) => s.playback.speed);
  const loop = useSimStore((s) => s.playback.loop);
  const hasTraj = useSimStore((s) => !!s.plan?.trajectory);
  const hasMoves = useSimStore((s) => s.program.moves.length > 0);
  const stop = useSimStore((s) => s.stop);
  const step = useSimStore((s) => s.step);
  const setSpeed = useSimStore((s) => s.setSpeed);
  const setLoop = useSimStore((s) => s.setLoop);
  const playing = status === 'playing';
  const pct = Math.round(speed * 100);

  return (
    <div className="transport">
      <div className="row">
        <IconButton
          icon="stepBack"
          label="Step to previous move"
          tip="Previous move ( , )"
          disabled={!hasMoves}
          onClick={() => step(-1)}
        />
        <IconButton
          icon={playing ? 'pause' : 'play'}
          variant="primary"
          label={playing ? 'Pause' : 'Play'}
          tip={playing ? 'Pause (Space)' : 'Play (Space)'}
          disabled={!hasMoves}
          onClick={commands.togglePlay}
        />
        <IconButton icon="stop" label="Stop and rewind" disabled={!hasTraj} onClick={stop} />
        <IconButton
          icon="stepFwd"
          label="Step to next move"
          tip="Next move ( . )"
          disabled={!hasMoves}
          onClick={() => step(1)}
        />
        <IconButton
          icon="loop"
          label="Loop playback"
          active={loop}
          aria-pressed={loop}
          onClick={() => setLoop(!loop)}
        />
        <span className="grow" />
        <label className="speed">
          <span className="muted small">Speed</span>
          <input
            type="range"
            className="slider slider-compact"
            aria-label="Playback speed (percent)"
            min={5}
            max={400}
            step={5}
            value={pct}
            style={{ '--pct': `${((pct - 5) / 395) * 100}%` } as CSSProperties}
            onChange={(e) => setSpeed(Number(e.target.value) / 100)}
            onDoubleClick={() => setSpeed(1)}
            data-tip="Double-click to reset to 100%"
          />
          <span className="mono speed-value">{pct}%</span>
        </label>
      </div>
      <Scrubber />
    </div>
  );
}

function IssueList() {
  const issues = useSimStore((s) => s.plan?.issues);
  const select = useSimStore((s) => s.selectMove);
  const seek = useSimStore((s) => s.seek);
  if (!issues || issues.length === 0) return null;
  const errors = issues.filter((i) => i.severity === 'error').length;
  return (
    <Group
      title="Plan issues"
      aside={
        <Badge tone={errors > 0 ? 'danger' : 'warn'}>
          {errors > 0
            ? `${errors} error${errors > 1 ? 's' : ''}`
            : `${issues.length} warning${issues.length > 1 ? 's' : ''}`}
        </Badge>
      }
    >
      <ul className="issue-list">
        {issues.map((issue, i) => (
          <li key={i}>
            <button
              type="button"
              className={`issue issue-${issue.severity}`}
              onClick={() => {
                select(issue.moveId);
                if (issue.time !== undefined) seek(issue.time);
              }}
            >
              <Icon name={issue.severity === 'error' ? 'alert' : 'warning'} size={13} />
              <span className="issue-kind">{issue.kind.replace('-', ' ')}</span>
              <span className="issue-msg">{issue.message}</span>
              {issue.time !== undefined && (
                <span className="mono muted">{fmt(issue.time, 2)}s</span>
              )}
            </button>
          </li>
        ))}
      </ul>
    </Group>
  );
}

function ProgramHeader() {
  const program = useSimStore((s) => s.program);
  const renameProgram = useSimStore((s) => s.renameProgram);
  const add = useSimStore((s) => s.addWaypointFromCurrent);
  const setStart = useSimStore((s) => s.setProgramStartFromCurrent);
  const clear = useSimStore((s) => s.clearProgram);
  const setQ = useSimStore((s) => s.setQ);
  const playing = useSimStore((s) => s.playback.status === 'playing');
  const hasGripper = useSimStore((s) => !!s.robot.gripper);
  const labels = gripperLabels(useSimStore((s) => s.robot.gripper?.kind));

  const addButtons: { type: MoveType; label: string; tip: string; disabled?: boolean }[] = [
    { type: 'joint', label: 'PTP', tip: 'Joint-space move to the current pose' },
    { type: 'linear', label: 'LIN', tip: 'Straight-line TCP move to the current pose' },
    { type: 'circular', label: 'CIRC', tip: 'Circular arc; touch up the via point afterwards' },
    { type: 'wait', label: 'Wait', tip: 'Pause for a fixed time' },
    {
      type: 'gripper',
      label: 'Grip',
      tip: hasGripper
        ? `Gripper move: ${labels.close.toLowerCase()} if the ${labels.noun} is ${labels.open === 'Open' ? 'open' : 'released'} at this point in the program, otherwise ${labels.open.toLowerCase()}`
        : 'This robot has no gripper. Mount one in the Robot panel.',
      disabled: !hasGripper,
    },
  ];

  return (
    <>
      <div className="row">
        <TextField
          className="grow"
          label="Program name"
          value={program.name}
          onCommit={(name) => renameProgram(name.trim() || 'Untitled program')}
        />
      </div>
      <div className="add-moves" role="group" aria-label="Add move from current pose">
        {addButtons.map((b) => (
          <Button
            key={b.type}
            size="sm"
            icon={MOVE_ICON[b.type]}
            disabled={playing || b.disabled}
            onClick={() => add(b.type)}
            tip={b.tip}
          >
            {b.label}
          </Button>
        ))}
      </div>
      <div className="row wrap small-gap">
        <Button
          size="sm"
          variant="ghost"
          icon="flag"
          disabled={playing}
          onClick={setStart}
          tip="Use the current joint configuration as the program start"
        >
          Set start
        </Button>
        <Button
          size="sm"
          variant="ghost"
          icon="goTo"
          disabled={playing}
          onClick={() => setQ([...program.start])}
          tip="Move the robot to the program start"
        >
          Go to start
        </Button>
        <span className="grow" />
        <IconButton
          icon="folder"
          size="sm"
          variant="ghost"
          label="Open program"
          onClick={() => void commands.openProgram()}
        />
        <IconButton
          icon="download"
          size="sm"
          variant="ghost"
          label="Save program"
          onClick={commands.saveProgram}
        />
        <IconButton
          icon="chart"
          size="sm"
          variant="ghost"
          label="Export trajectory CSV"
          onClick={commands.exportCSV}
        />
        <IconButton
          icon="trash"
          size="sm"
          variant="ghost"
          label="Clear program"
          disabled={program.moves.length === 0}
          onClick={() => {
            if (window.confirm(`Delete all ${program.moves.length} moves?`)) clear();
          }}
        />
      </div>
    </>
  );
}

function ProgramBadge() {
  const count = useSimStore((s) => s.program.moves.length);
  const duration = useSimStore((s) => s.plan?.trajectory?.duration);
  if (count === 0) return null;
  return (
    <span className="panel-badge mono">
      {count} · {duration !== undefined ? `${fmt(duration, 1)}s` : '—'}
    </span>
  );
}

export function ProgramPanel() {
  return (
    <Panel id="program" title="Program" icon="list" badge={<ProgramBadge />}>
      <ProgramHeader />
      <MoveList />
      <TransportBar />
      <IssueList />
    </Panel>
  );
}
