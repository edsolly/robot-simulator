import {
  GRIPPER_KIND_NAMES,
  GRIPPER_PRESETS,
  findGripperPreset,
  getGripperPreset,
  gripperTipDistance,
} from '@core';
import type { GripperSpec } from '@core';
import { useSimStore } from '@state';
import { Select } from '../components/controls';
import { fmt, M2MM } from '../format';
import { toast } from '../uiStore';

const NONE = 'none';
const CUSTOM = '__custom__';

const mmText = (m: number, digits = 0) => `${fmt(m * M2MM, digits)} mm`;

/** Key dimensions of a gripper, as label/value rows. */
function specRows(spec: GripperSpec): [string, string][] {
  const rows: [string, string][] = [['Type', GRIPPER_KIND_NAMES[spec.kind]]];
  if (spec.kind === 'vacuum') {
    rows.push(['Cup', `⌀ ${mmText(spec.cupRadius * 2)}`]);
  } else {
    rows.push(['Grip range', `${mmText(spec.minGap)} – ${mmText(spec.maxGap)}`]);
  }
  rows.push(['Length', mmText(gripperTipDistance(spec, 0))]);
  rows.push([
    spec.kind === 'vacuum' ? 'Suction time' : 'Stroke time',
    `${fmt(spec.strokeTime, 2)} s`,
  ]);
  return rows;
}

/** Mounts, swaps or removes the end-effector on the current robot. */
export function GripperPicker() {
  const spec = useSimStore((s) => s.robot.gripper);
  const mountGripper = useSimStore((s) => s.mountGripper);
  const hasProgram = useSimStore((s) => s.program.moves.length > 0);
  const preset = findGripperPreset(spec);
  const value = !spec ? NONE : (preset?.id ?? CUSTOM);

  const options = [
    { value: NONE, label: 'None (bare flange)' },
    ...GRIPPER_PRESETS.map((p) => ({
      value: p.id,
      label: p.name,
      group: GRIPPER_KIND_NAMES[p.spec.kind],
    })),
    ...(value === CUSTOM ? [{ value: CUSTOM, label: 'Custom (from file)', group: 'Custom' }] : []),
  ];

  return (
    <div className="stack">
      <Select
        label="Gripper"
        value={value}
        options={options}
        onChange={(id) => {
          if (id === value || id === CUSTOM) return;
          const next = id === NONE ? null : (getGripperPreset(id)?.spec ?? null);
          mountGripper(next);
          const name = id === NONE ? null : getGripperPreset(id)?.name;
          const detail = hasProgram ? 'The program was replanned for the new TCP.' : undefined;
          if (name) toast.success(`Mounted ${name}`, detail);
          else toast.info('Gripper removed', detail);
        }}
      />
      {spec ? (
        <>
          {preset && <p className="muted small">{preset.description}</p>}
          <div className="kv-grid">
            {specRows(spec).map(([k, v]) => (
              <span key={k} style={{ display: 'contents' }}>
                <span>{k}</span>
                <span className="mono">{v}</span>
              </span>
            ))}
          </div>
        </>
      ) : (
        <p className="muted small">
          No gripper. Mount one to pick up parts; the TCP moves to its grasp point.
        </p>
      )}
    </div>
  );
}
