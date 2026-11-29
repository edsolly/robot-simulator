import { useMemo, useState } from 'react';
import {
  defaultIKTargetMode,
  mat4FromRPY,
  mat4Translation,
  quatFromMat4,
  rpyFromMat4,
  supportsAnalyticIK,
} from '@core';
import type { IKBranch, IKTargetMode, Mat4 } from '@core';
import { useSimStore } from '@state';
import type { IKMode } from '@state';
import { copyText } from '../actions';
import { Badge, Button, IconButton, NumberField, Segmented } from '../components/controls';
import { Group, Panel } from '../components/Panel';
import { DEG2RAD, fmt, fmtCompact, M2MM, MM2M, RAD2DEG } from '../format';
import { toast } from '../uiStore';

interface PoseDisplay {
  xyz: [number, number, number];
  rpy: [number, number, number];
  quat: [number, number, number, number];
}

function poseDisplay(tcp: Mat4): PoseDisplay {
  const t = mat4Translation(tcp);
  const r = rpyFromMat4(tcp);
  return {
    xyz: [t[0] * M2MM, t[1] * M2MM, t[2] * M2MM],
    rpy: [r[0] * RAD2DEG, r[1] * RAD2DEG, r[2] * RAD2DEG],
    quat: quatFromMat4(tcp),
  };
}

function poseText(p: PoseDisplay): string {
  return [
    `x=${fmt(p.xyz[0], 2)} y=${fmt(p.xyz[1], 2)} z=${fmt(p.xyz[2], 2)} mm`,
    `roll=${fmt(p.rpy[0], 3)} pitch=${fmt(p.rpy[1], 3)} yaw=${fmt(p.rpy[2], 3)} deg`,
    `quat_xyzw=[${p.quat.map((v) => fmt(v, 6)).join(', ')}]`,
  ].join('\n');
}

/** Live TCP readout; the only part of the panel that re-renders as the robot moves. */
function TcpReadout() {
  const tcp = useSimStore((s) => s.fk.tcp);
  const p = poseDisplay(tcp);
  const cells: [string, number, string, number][] = [
    ['X', p.xyz[0], 'mm', 2],
    ['Y', p.xyz[1], 'mm', 2],
    ['Z', p.xyz[2], 'mm', 2],
    ['Roll', p.rpy[0], '°', 2],
    ['Pitch', p.rpy[1], '°', 2],
    ['Yaw', p.rpy[2], '°', 2],
  ];
  return (
    <>
      <div className="readout-grid" role="group" aria-label="TCP pose">
        {cells.map(([k, v, unit, digits]) => (
          <div className="readout" key={k}>
            <span className="readout-key">{k}</span>
            <span className="readout-value mono">{fmt(v, digits)}</span>
            <span className="readout-unit">{unit}</span>
          </div>
        ))}
      </div>
      <div className="quat-row mono" aria-label="Quaternion x y z w">
        <span className="readout-key">q</span>
        {p.quat.map((v, i) => (
          <span key={i} data-tip={['x', 'y', 'z', 'w'][i]}>
            {fmt(v, 4)}
          </span>
        ))}
      </div>
    </>
  );
}

type TargetField = 'x' | 'y' | 'z' | 'roll' | 'pitch' | 'yaw';
type Target = Record<TargetField, number>;

function currentTarget(): Target {
  const p = poseDisplay(useSimStore.getState().fk.tcp);
  return { x: p.xyz[0], y: p.xyz[1], z: p.xyz[2], roll: p.rpy[0], pitch: p.rpy[1], yaw: p.rpy[2] };
}

function TargetEntry() {
  const [target, setTarget] = useState<Target>(currentTarget);
  const setTcpTarget = useSimStore((s) => s.setTcpTarget);
  const robot = useSimStore((s) => s.robot);
  const modeNote = useMemo(() => TARGET_MODE[defaultIKTargetMode(robot)].note, [robot]);

  const fields: [TargetField, string, string][] = [
    ['x', 'X', 'mm'],
    ['y', 'Y', 'mm'],
    ['z', 'Z', 'mm'],
    ['roll', 'Roll', '°'],
    ['pitch', 'Pitch', '°'],
    ['yaw', 'Yaw', '°'],
  ];

  const moveTo = () => {
    const m = mat4FromRPY(
      [target.roll * DEG2RAD, target.pitch * DEG2RAD, target.yaw * DEG2RAD],
      [target.x * MM2M, target.y * MM2M, target.z * MM2M],
    );
    setTcpTarget(m);
    const { ikStatus, ikMode } = useSimStore.getState();
    if (!ikStatus.ok) {
      toast.warning(
        'Target not reached',
        ikMode === 'analytic'
          ? 'No analytic solution within joint limits.'
          : `Closest solution is ${fmt(ikStatus.positionError * M2MM, 1)} mm away.`,
      );
    }
  };

  return (
    <Group
      title="Target"
      aside={
        <Button
          size="sm"
          variant="ghost"
          icon="crosshair"
          onClick={() => setTarget(currentTarget())}
          tip="Fill with the current TCP pose"
        >
          From current
        </Button>
      }
    >
      <div className="target-grid">
        {fields.map(([key, label, unit]) => (
          <label className="target-cell" key={key}>
            <span className="readout-key">{label}</span>
            <NumberField
              label={`Target ${label} (${unit === 'mm' ? 'millimetres' : 'degrees'})`}
              value={target[key]}
              unit={unit}
              digits={unit === 'mm' ? 1 : 2}
              step={unit === 'mm' ? 1 : 1}
              onCommit={(v) => setTarget((t) => ({ ...t, [key]: v }))}
            />
          </label>
        ))}
      </div>
      {modeNote && (
        <p className="muted small" role="note">
          {modeNote}
        </p>
      )}
      <Button variant="primary" icon="goTo" className="full" onClick={moveTo}>
        Move to target
      </Button>
    </Group>
  );
}

const TARGET_MODE: Record<IKTargetMode, { label: string; tip: string; note?: string }> = {
  pose: {
    label: 'Full pose',
    tip: 'Position and full orientation (6 constraints)',
  },
  'position-axis': {
    label: 'Position + approach axis',
    tip: 'Position plus the tool Z (approach) direction; the twist about it follows from the arm (5 constraints)',
    note: 'This arm has 5 joints: only the tool Z (approach) axis of the roll/pitch/yaw entry is matched; the twist about it follows from the arm.',
  },
  position: {
    label: 'Position only',
    tip: 'Only the TCP position is matched',
    note: 'This arm has fewer than 5 joints: orientation entries are ignored.',
  },
};

const branchLabel = (b: IKBranch) =>
  `${b.shoulder === 'left' ? 'Left' : 'Right'} · elbow ${b.elbow} · ${b.wrist === 'flip' ? 'flip' : 'no flip'}`;

function IkControls() {
  const robot = useSimStore((s) => s.robot);
  const mode = useSimStore((s) => s.ikMode);
  const setMode = useSimStore((s) => s.setIkMode);
  const solutions = useSimStore((s) => s.analyticSolutions);
  const selected = useSimStore((s) => s.selectedBranch);
  const selectBranch = useSimStore((s) => s.selectBranch);
  const setTcpTarget = useSimStore((s) => s.setTcpTarget);
  const analytic = useMemo(() => supportsAnalyticIK(robot), [robot]);
  const targetMode = useMemo(() => defaultIKTargetMode(robot), [robot]);

  return (
    <Group title="Inverse kinematics">
      <div className="kv-grid">
        <span data-tip="Which part of a target pose IK must match for this robot">Target</span>
        <span>
          <Badge
            tone={targetMode === 'pose' ? 'neutral' : 'accent'}
            tip={TARGET_MODE[targetMode].tip}
          >
            {TARGET_MODE[targetMode].label}
          </Badge>
        </span>
      </div>
      <Segmented<IKMode>
        label="IK solver"
        value={mode}
        onChange={(m) => {
          setMode(m);
          // Solve at the current pose so the branch list is populated immediately.
          if (m === 'analytic') setTcpTarget(useSimStore.getState().fk.tcp);
        }}
        className="full"
        options={[
          {
            value: 'dls',
            label: 'Numerical (DLS)',
            tip: 'Damped least squares, works for any arm',
          },
          {
            value: 'analytic',
            label: 'Analytic',
            disabled: !analytic,
            tip: analytic
              ? 'Closed-form solution (up to 8 branches)'
              : 'Requires a spherical-wrist 6R arm or the built-in 5-axis geometry',
          },
        ]}
      />
      {mode === 'analytic' && (
        <ul className="branch-list" aria-label="Analytic IK solutions">
          {solutions.length === 0 && (
            <li className="muted small">Move the TCP to compute solutions.</li>
          )}
          {solutions.map((sol, i) => (
            <li key={i}>
              <button
                type="button"
                className={`branch ${selected === i ? 'is-selected' : ''}`}
                aria-pressed={selected === i}
                onClick={() => selectBranch(i)}
              >
                <span className="branch-index mono">{i + 1}</span>
                <span className="branch-label">{branchLabel(sol.branch)}</span>
                {sol.withinLimits ? (
                  <Badge tone="ok" tip="All joints within limits">
                    ok
                  </Badge>
                ) : (
                  <Badge tone="danger" tip="Violates joint limits">
                    limits
                  </Badge>
                )}
              </button>
            </li>
          ))}
        </ul>
      )}
    </Group>
  );
}

function AnalysisReadout() {
  const a = useSimStore((s) => s.analysis);
  const ik = useSimStore((s) => s.ikStatus);
  const sev = a.singularity.severity;
  const tone = !a.singularity.near ? 'ok' : sev >= 0.7 ? 'danger' : 'warn';
  return (
    <Group title="Conditioning">
      <div className="kv-grid">
        <span data-tip="Yoshikawa manipulability √det(J·Jᵀ)">Manipulability</span>
        <span className="mono">{fmtCompact(a.manipulability)}</span>
        <span data-tip="σmax / σmin of the Jacobian">Condition no.</span>
        <span className="mono">{fmtCompact(a.conditionNumber)}</span>
        <span>Singularity</span>
        <span>
          <Badge tone={tone}>
            {a.singularity.near ? a.singularity.kind : 'none'} · {fmt(sev * 100, 0)}%
          </Badge>
        </span>
        <span>IK residual</span>
        <span className="mono">
          {ik.ok || Number.isFinite(ik.positionError)
            ? `${fmt(ik.positionError * M2MM, 3)} mm`
            : '—'}
        </span>
      </div>
      <div className="sv-bars" aria-label="Singular values">
        {a.singularValues.map((v, i) => {
          const max = a.singularValues[0] ?? 1;
          return (
            <span
              key={i}
              data-tip={`σ${i + 1} = ${fmtCompact(v)}`}
              style={{ height: `${Math.max(3, (v / (max || 1)) * 100)}%` }}
            />
          );
        })}
      </div>
    </Group>
  );
}

export function PosePanel() {
  return (
    <Panel
      id="pose"
      title="Pose"
      icon="target"
      actions={
        <IconButton
          icon="copy"
          size="sm"
          variant="ghost"
          label="Copy TCP pose"
          onClick={() =>
            void copyText(poseText(poseDisplay(useSimStore.getState().fk.tcp)), 'TCP pose')
          }
        />
      }
    >
      <TcpReadout />
      <TargetEntry />
      <IkControls />
      <AnalysisReadout />
    </Panel>
  );
}
