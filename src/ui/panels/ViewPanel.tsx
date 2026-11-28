import { useState } from 'react';
import { useSimStore } from '@state';
import type { CameraPreset, GizmoMode, ViewSettings } from '@state';
import { Button, Segmented, Select, Toggle } from '../components/controls';
import { Group, Panel } from '../components/Panel';

type BoolKey = {
  [K in keyof ViewSettings]: ViewSettings[K] extends boolean ? K : never;
}[keyof ViewSettings];

const TOGGLES: { key: BoolKey; label: string; hint?: string; shortcut?: string }[] = [
  { key: 'grid', label: 'Grid', shortcut: 'G' },
  { key: 'frames', label: 'Joint frames', hint: 'RGB = XYZ triads', shortcut: 'T' },
  { key: 'trail', label: 'TCP trail', shortcut: 'L' },
  { key: 'ellipsoid', label: 'Manipulability ellipsoid', hint: 'Tinted by singularity' },
  { key: 'collisionShapes', label: 'Collision shapes' },
];

const PRESETS: { value: CameraPreset; label: string; tip: string }[] = [
  { value: 'iso', label: 'Iso', tip: 'Isometric (I)' },
  { value: 'front', label: 'Front', tip: 'Front (Numpad 1)' },
  { value: 'side', label: 'Side', tip: 'Side (Numpad 3)' },
  { value: 'top', label: 'Top', tip: 'Top (Numpad 7)' },
  { value: 'tcp', label: 'TCP', tip: 'Focus on the tool (F)' },
];

function ViewToggle({
  k,
  label,
  hint,
  shortcut,
}: {
  k: BoolKey;
  label: string;
  hint?: string;
  shortcut?: string;
}) {
  const value = useSimStore((s) => s.view[k]);
  const setView = useSimStore((s) => s.setView);
  return (
    <Toggle
      label={label}
      hint={hint}
      tip={shortcut ? `Shortcut: ${shortcut}` : undefined}
      checked={value}
      onChange={(v) => setView({ [k]: v })}
    />
  );
}

function Workspace() {
  const enabled = useSimStore((s) => s.view.workspace);
  const busy = useSimStore((s) => s.workspaceBusy);
  const hasPoints = useSimStore((s) => s.workspacePoints !== null);
  const setView = useSimStore((s) => s.setView);
  const compute = useSimStore((s) => s.computeWorkspace);
  const [count, setCount] = useState('30000');
  return (
    <Group title="Workspace">
      <Toggle
        label="Reachable workspace"
        hint={
          busy ? 'Sampling…' : hasPoints ? 'Point cloud of TCP positions' : 'Computed on first use'
        }
        checked={enabled}
        onChange={(v) => setView({ workspace: v })}
      />
      <div className="row">
        <Select
          label="Workspace sample count"
          value={count}
          onChange={setCount}
          className="grow"
          options={[
            { value: '10000', label: '10k samples' },
            { value: '30000', label: '30k samples' },
            { value: '100000', label: '100k samples' },
          ]}
        />
        <Button
          size="sm"
          icon="refresh"
          disabled={busy}
          onClick={() => {
            compute(Number(count));
            if (!enabled) setView({ workspace: true });
          }}
        >
          {busy ? 'Computing…' : 'Compute'}
        </Button>
      </div>
      {busy && (
        <div
          className="progress-indeterminate"
          role="progressbar"
          aria-label="Computing workspace"
        />
      )}
    </Group>
  );
}

export function ViewPanel() {
  const gizmo = useSimStore((s) => s.view.gizmo);
  const performance = useSimStore((s) => s.view.performance);
  const setView = useSimStore((s) => s.setView);
  const requestPreset = useSimStore((s) => s.requestCameraPreset);
  const clearTrail = useSimStore((s) => s.clearTrail);

  return (
    <Panel id="view" title="View" icon="eye" defaultOpen={false}>
      <Group title="Camera">
        <div className="preset-row" role="group" aria-label="Camera presets">
          {PRESETS.map((p) => (
            <Button key={p.value} size="sm" onClick={() => requestPreset(p.value)} tip={p.tip}>
              {p.label}
            </Button>
          ))}
        </div>
      </Group>
      <Group title="Gizmo">
        <Segmented<GizmoMode>
          label="Gizmo mode"
          value={gizmo}
          onChange={(g) => setView({ gizmo: g })}
          className="full"
          options={[
            { value: 'translate', label: 'Translate', tip: 'W' },
            { value: 'rotate', label: 'Rotate', tip: 'E' },
            { value: 'off', label: 'Off', tip: 'Q' },
          ]}
        />
      </Group>
      <Group
        title="Overlays"
        aside={
          <Button size="sm" variant="ghost" onClick={clearTrail}>
            Clear trail
          </Button>
        }
      >
        {TOGGLES.map((t) => (
          <ViewToggle key={t.key} k={t.key} label={t.label} hint={t.hint} shortcut={t.shortcut} />
        ))}
      </Group>
      <Workspace />
      <Group title="Rendering">
        <Toggle
          label="Performance mode"
          hint="Disables AO, bloom and shadows; caps pixel ratio"
          tip="Shortcut: P"
          checked={performance}
          onChange={(v) => setView({ performance: v })}
        />
      </Group>
    </Panel>
  );
}
