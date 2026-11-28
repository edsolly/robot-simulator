import { useState } from 'react';
import { BUILTIN_ROBOTS, compileDH } from '@core';
import type { DHConvention, DHRow, JointType, RobotModel } from '@core';
import { useSimStore } from '@state';
import { Icon } from '../components/Icon';
import { Button, IconButton, NumberField, Segmented, TextField } from '../components/controls';
import { DEG2RAD, MM2M, M2MM, RAD2DEG } from '../format';
import { toast } from '../uiStore';

/** One editable DH row in display units (mm, deg). */
interface DraftRow {
  key: number;
  type: JointType;
  a: number;
  alpha: number;
  d: number;
  theta: number;
  min: number;
  max: number;
  name: string;
  /** SI, preserved from the source row. */
  maxVelocity: number;
  maxAcceleration: number;
}

let rowKey = 0;

const DEFAULT_LIMITS = {
  revolute: { min: -180, max: 180, maxVelocity: Math.PI, maxAcceleration: 2 * Math.PI },
  prismatic: { min: 0, max: 500, maxVelocity: 0.5, maxAcceleration: 1 },
};

function toDraft(row: DHRow, i: number): DraftRow {
  const lin = row.type === 'prismatic' ? M2MM : RAD2DEG;
  return {
    key: rowKey++,
    type: row.type,
    a: row.a * M2MM,
    alpha: row.alpha * RAD2DEG,
    d: row.d * M2MM,
    theta: row.theta * RAD2DEG,
    min: row.limits.min * lin,
    max: row.limits.max * lin,
    name: row.name ?? `joint_${i + 1}`,
    maxVelocity: row.limits.maxVelocity,
    maxAcceleration: row.limits.maxAcceleration,
  };
}

function fromDraft(r: DraftRow): DHRow {
  const lin = r.type === 'prismatic' ? MM2M : DEG2RAD;
  return {
    type: r.type,
    a: r.a * MM2M,
    alpha: r.alpha * DEG2RAD,
    d: r.d * MM2M,
    theta: r.theta * DEG2RAD,
    name: r.name.trim() || undefined,
    limits: {
      min: r.min * lin,
      max: r.max * lin,
      maxVelocity: r.maxVelocity,
      maxAcceleration: r.maxAcceleration,
    },
  };
}

const newRow = (i: number, type: JointType = 'revolute'): DraftRow => ({
  key: rowKey++,
  type,
  a: 0,
  alpha: 0,
  d: type === 'prismatic' ? 0 : 100,
  theta: 0,
  name: `joint_${i + 1}`,
  ...DEFAULT_LIMITS[type],
});

/** Generic PUMA-like 6R table used when the current robot is not DH-based. */
const GENERIC_ROWS: DHRow[] = [
  [0, 90, 400, 0],
  [450, 0, 0, 0],
  [50, 90, 0, 0],
  [0, -90, 420, 0],
  [0, 90, 0, 0],
  [0, 0, 80, 0],
].map(([a, alpha, d, theta], i) => ({
  type: 'revolute' as const,
  a: a! * MM2M,
  alpha: alpha! * DEG2RAD,
  d: d! * MM2M,
  theta: theta! * DEG2RAD,
  name: `joint_${i + 1}`,
  limits: {
    min: -170 * DEG2RAD,
    max: 170 * DEG2RAD,
    maxVelocity: Math.PI,
    maxAcceleration: 2 * Math.PI,
  },
}));

function initialSource(robot: RobotModel): { convention: DHConvention; rows: DHRow[] } {
  if (robot.source.kind === 'dh') return robot.source;
  const fallback = BUILTIN_ROBOTS.find((r) => r.source.kind === 'dh')?.source;
  if (fallback && fallback.kind === 'dh') return fallback;
  return { convention: 'standard', rows: GENERIC_ROWS };
}

function validate(rows: DraftRow[]): string[] {
  const errors: string[] = [];
  if (rows.length === 0) errors.push('Add at least one joint.');
  if (rows.length > 12) errors.push('At most 12 joints are supported.');
  const names = new Set<string>();
  rows.forEach((r, i) => {
    const n = `Row ${i + 1}`;
    const values = [r.a, r.alpha, r.d, r.theta, r.min, r.max];
    if (values.some((v) => !Number.isFinite(v))) errors.push(`${n}: all values must be numbers.`);
    if (!(r.min < r.max)) errors.push(`${n}: lower limit must be below upper limit.`);
    if (r.type === 'revolute' && (r.min < -720 || r.max > 720)) {
      errors.push(`${n}: revolute limits must lie within ±720°.`);
    }
    const name = r.name.trim();
    if (name && names.has(name)) errors.push(`${n}: duplicate joint name "${name}".`);
    names.add(name);
  });
  return errors;
}

export function DHEditor() {
  const [init] = useState(() => {
    const robot = useSimStore.getState().robot;
    const src = initialSource(robot);
    return {
      convention: src.convention,
      rows: src.rows.map(toDraft),
      name:
        robot.source.kind === 'dh' && !useSimStore.getState().robotIsBuiltin
          ? robot.name
          : 'Custom DH arm',
    };
  });
  const [convention, setConvention] = useState<DHConvention>(init.convention);
  const [rows, setRows] = useState<DraftRow[]>(init.rows);
  const [name, setName] = useState(init.name);
  const [errors, setErrors] = useState<string[]>([]);
  const [dirty, setDirty] = useState(false);
  const isDhRobot = useSimStore((s) => s.robot.source.kind === 'dh');

  const patchRow = (key: number, patch: Partial<DraftRow>) => {
    setRows((rs) => rs.map((r) => (r.key === key ? { ...r, ...patch } : r)));
    setDirty(true);
  };

  const setType = (r: DraftRow, type: JointType) => {
    if (type === r.type) return;
    patchRow(r.key, { type, ...DEFAULT_LIMITS[type] });
  };

  const apply = () => {
    const errs = validate(rows);
    setErrors(errs);
    if (errs.length > 0) return;
    const { robot, program, setRobot } = useSimStore.getState();
    if (
      program.moves.length > 0 &&
      !window.confirm('Applying a new DH table clears the current program. Continue?')
    ) {
      return;
    }
    const dhRows = rows.map(fromDraft);
    const home = dhRows.map((r) =>
      r.limits.min <= 0 && r.limits.max >= 0 ? 0 : (r.limits.min + r.limits.max) / 2,
    );
    try {
      const model = compileDH(convention, dhRows, {
        id: `custom-dh-${Date.now().toString(36)}`,
        name: name.trim() || 'Custom DH arm',
        home,
        ...(robot.source.kind === 'dh' ? { base: robot.base, tool: robot.tool } : {}),
      });
      setRobot(model);
      setDirty(false);
      toast.success(
        `Applied DH table`,
        `${model.name}: ${model.joints.length} joints (${convention})`,
      );
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      setErrors([msg]);
      toast.error('DH compile failed', msg);
    }
  };

  const reset = () => {
    const src = initialSource(useSimStore.getState().robot);
    setConvention(src.convention);
    setRows(src.rows.map(toDraft));
    setErrors([]);
    setDirty(false);
  };

  const lin = (r: DraftRow) => (r.type === 'prismatic' ? 'mm' : '°');

  return (
    <div className="stack">
      <div className="row">
        <Segmented
          label="DH convention"
          size="sm"
          value={convention}
          onChange={(c) => {
            setConvention(c);
            setDirty(true);
          }}
          options={[
            {
              value: 'standard',
              label: 'Standard',
              tip: 'Distal DH (Spong): Rz(θ)·Tz(d)·Tx(a)·Rx(α)',
            },
            {
              value: 'modified',
              label: 'Modified',
              tip: 'Proximal DH (Craig): Rx(α)·Tx(a)·Rz(θ)·Tz(d)',
            },
          ]}
        />
        <TextField
          className="grow"
          label="Robot name"
          value={name}
          onCommit={(v) => {
            setName(v);
            setDirty(true);
          }}
        />
      </div>

      <div className="table-scroll">
        <table className="dh-table">
          <thead>
            <tr>
              <th scope="col">#</th>
              <th scope="col" data-tip="Revolute (R) or prismatic (P)">
                Type
              </th>
              <th
                scope="col"
                data-tip={convention === 'modified' ? 'a(i-1), mm' : 'Link length a, mm'}
              >
                a
              </th>
              <th
                scope="col"
                data-tip={convention === 'modified' ? 'α(i-1), degrees' : 'Link twist α, degrees'}
              >
                α
              </th>
              <th scope="col" data-tip="Link offset d, mm (prismatic: offset added to q)">
                d
              </th>
              <th scope="col" data-tip="Joint angle offset θ, degrees">
                θ
              </th>
              <th scope="col" data-tip="Lower limit (° or mm)">
                min
              </th>
              <th scope="col" data-tip="Upper limit (° or mm)">
                max
              </th>
              <th scope="col">
                <span className="sr-only">Remove</span>
              </th>
            </tr>
          </thead>
          <tbody>
            {rows.map((r, i) => (
              <tr key={r.key}>
                <th scope="row" className="mono" title={r.name}>
                  {i + 1}
                </th>
                <td>
                  <button
                    type="button"
                    className={`type-pill type-${r.type}`}
                    aria-label={`Joint ${i + 1} type: ${r.type}. Click to toggle.`}
                    data-tip="Toggle revolute / prismatic"
                    onClick={() => setType(r, r.type === 'revolute' ? 'prismatic' : 'revolute')}
                  >
                    {r.type === 'revolute' ? 'R' : 'P'}
                  </button>
                </td>
                <td>
                  <NumberField
                    label={`Row ${i + 1} a (mm)`}
                    value={r.a}
                    digits={1}
                    onCommit={(v) => patchRow(r.key, { a: v })}
                  />
                </td>
                <td>
                  <NumberField
                    label={`Row ${i + 1} alpha (deg)`}
                    value={r.alpha}
                    digits={1}
                    step={15}
                    onCommit={(v) => patchRow(r.key, { alpha: v })}
                  />
                </td>
                <td>
                  <NumberField
                    label={`Row ${i + 1} d (mm)`}
                    value={r.d}
                    digits={1}
                    onCommit={(v) => patchRow(r.key, { d: v })}
                  />
                </td>
                <td>
                  <NumberField
                    label={`Row ${i + 1} theta offset (deg)`}
                    value={r.theta}
                    digits={1}
                    step={15}
                    onCommit={(v) => patchRow(r.key, { theta: v })}
                  />
                </td>
                <td>
                  <NumberField
                    label={`Row ${i + 1} lower limit (${lin(r)})`}
                    value={r.min}
                    digits={0}
                    step={5}
                    onCommit={(v) => patchRow(r.key, { min: v })}
                  />
                </td>
                <td>
                  <NumberField
                    label={`Row ${i + 1} upper limit (${lin(r)})`}
                    value={r.max}
                    digits={0}
                    step={5}
                    onCommit={(v) => patchRow(r.key, { max: v })}
                  />
                </td>
                <td>
                  <IconButton
                    icon="x"
                    size="sm"
                    variant="ghost"
                    label={`Remove row ${i + 1}`}
                    onClick={() => {
                      setRows((rs) => rs.filter((x) => x.key !== r.key));
                      setDirty(true);
                    }}
                  />
                </td>
              </tr>
            ))}
          </tbody>
        </table>
      </div>

      <div className="row wrap">
        <Button
          size="sm"
          icon="plus"
          onClick={() => {
            setRows((rs) => [...rs, newRow(rs.length)]);
            setDirty(true);
          }}
        >
          Revolute
        </Button>
        <Button
          size="sm"
          icon="plus"
          onClick={() => {
            setRows((rs) => [...rs, newRow(rs.length, 'prismatic')]);
            setDirty(true);
          }}
        >
          Prismatic
        </Button>
        <span className="grow" />
        <Button
          size="sm"
          variant="ghost"
          onClick={() => setErrors(validate(rows))}
          tip="Check the table without applying"
        >
          Validate
        </Button>
        <Button
          size="sm"
          variant="ghost"
          icon="refresh"
          onClick={reset}
          tip="Revert to the current robot's table"
        >
          Reset
        </Button>
        <Button
          size="sm"
          variant="primary"
          icon="check"
          onClick={apply}
          disabled={!dirty && isDhRobot}
        >
          Apply
        </Button>
      </div>

      {errors.length > 0 && (
        <div className="callout callout-danger" role="alert">
          <Icon name="alert" size={14} />
          <ul className="plain-list">
            {errors.map((e) => (
              <li key={e}>{e}</li>
            ))}
          </ul>
        </div>
      )}
      <p className="muted small">
        Lengths in mm, angles in degrees. For prismatic rows the joint variable is added to d and
        limits are in mm. Velocity/acceleration limits are kept from the source table.
      </p>
    </div>
  );
}
