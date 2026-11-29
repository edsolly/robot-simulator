import { useState } from 'react';
import { BUILTIN_ROBOTS, getBuiltinRobot } from '@core';
import { useSimStore } from '@state';
import { importUrdf, openFiles, URDF_ACCEPT } from '../../io';
import type { UrdfImportResult } from '../../io';
import { Icon } from '../components/Icon';
import { Badge, Button, Select } from '../components/controls';
import { Panel, SubSection } from '../components/Panel';
import { fmt, mm } from '../format';
import { toast } from '../uiStore';
import { DHEditor } from './DHEditor';
import { GripperPicker } from './GripperPicker';

const CUSTOM = '__custom__';

function confirmDiscardProgram(): boolean {
  const { program } = useSimStore.getState();
  return (
    program.moves.length === 0 ||
    window.confirm(
      `Switching robots clears the current program (${program.moves.length} moves). Continue?`,
    )
  );
}

function RobotPicker() {
  const robot = useSimStore((s) => s.robot);
  const isBuiltin = useSimStore((s) => s.robotIsBuiltin);
  const setRobot = useSimStore((s) => s.setRobot);

  const options = [
    ...BUILTIN_ROBOTS.map((r) => ({ value: r.id, label: r.name, group: 'Built-in' })),
    ...(isBuiltin ? [] : [{ value: CUSTOM, label: robot.name, group: 'Custom' }]),
  ];

  return (
    <div className="stack">
      <Select
        label="Robot model"
        value={isBuiltin ? robot.id : CUSTOM}
        options={options}
        onChange={(id) => {
          if (id === CUSTOM) return;
          const next = getBuiltinRobot(id);
          if (!next || next === robot || !confirmDiscardProgram()) return;
          setRobot(next);
          toast.success(`Loaded ${next.name}`);
        }}
      />
      {robot.description && <p className="muted small">{robot.description}</p>}
      <div className="kv-grid">
        <span>Axes</span>
        <span className="mono">{robot.joints.length}</span>
        <span>Reach</span>
        <span className="mono">{fmt(mm(robot.meta.reach), 0)} mm</span>
        <span>Source</span>
        <span>{robot.source.kind === 'dh' ? `DH (${robot.source.convention})` : 'URDF'}</span>
        <span>Wrist</span>
        <span>
          {robot.meta.sphericalWrist ? (
            <Badge tone="accent" tip="Analytic IK available (8 branches)">
              spherical
            </Badge>
          ) : (
            <Badge tip="Numerical (DLS) IK only">offset</Badge>
          )}
        </span>
        {robot.meta.payloadKg !== undefined && (
          <>
            <span>Payload</span>
            <span className="mono">{fmt(robot.meta.payloadKg, 1)} kg</span>
          </>
        )}
      </div>
    </div>
  );
}

function UrdfImport() {
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState<string | null>(null);
  const [last, setLast] = useState<UrdfImportResult | null>(null);
  const [dragOver, setDragOver] = useState(false);

  const load = async (files: File[]) => {
    if (files.length === 0) return;
    if (!confirmDiscardProgram()) return;
    setBusy(true);
    setError(null);
    try {
      const result = await importUrdf(files);
      setLast(result);
      if (result.missingMeshes.length > 0) {
        toast.warning(
          `Imported ${result.model.name} with missing meshes`,
          `${result.missingMeshes.length} mesh file(s) not found; primitive shapes are shown instead.`,
        );
      } else {
        toast.success(
          `Imported ${result.model.name}`,
          `${result.model.joints.length} joints, ${result.meshCount} mesh files`,
        );
      }
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      setError(msg);
      toast.error('URDF import failed', msg);
    } finally {
      setBusy(false);
    }
  };

  return (
    <div className="stack">
      <div
        className={`dropzone ${dragOver ? 'is-over' : ''}`}
        onDragOver={(e) => {
          e.preventDefault();
          setDragOver(true);
        }}
        onDragLeave={() => setDragOver(false)}
        onDrop={(e) => {
          e.preventDefault();
          setDragOver(false);
          void load(Array.from(e.dataTransfer.files));
        }}
      >
        <Icon name="upload" size={18} />
        <span>
          Drop a <code>.urdf</code> and its mesh files here
        </span>
        <div className="row">
          <Button
            size="sm"
            icon="file"
            disabled={busy}
            onClick={async () =>
              void load(await openFiles({ accept: URDF_ACCEPT, multiple: true }))
            }
            tip="Select a .urdf plus any STL/DAE/OBJ/GLB meshes"
          >
            Files…
          </Button>
          <Button
            size="sm"
            icon="folder"
            disabled={busy}
            onClick={async () => void load(await openFiles({ directory: true, multiple: true }))}
            tip="Select a robot description package folder"
          >
            Folder…
          </Button>
        </div>
      </div>
      {busy && <p className="muted small">Parsing URDF…</p>}
      {error && (
        <div className="callout callout-danger" role="alert">
          <Icon name="alert" size={14} />
          <span>{error}</span>
        </div>
      )}
      {last && !error && (
        <div className="callout">
          <Icon name="check" size={14} />
          <div>
            <div>
              <strong>{last.model.name}</strong> from <code>{last.urdfPath}</code>
            </div>
            <div className="muted small">
              {last.model.joints.length} movable joints · {last.meshCount} mesh files
            </div>
            {last.missingMeshes.length > 0 && (
              <details className="small">
                <summary>{last.missingMeshes.length} missing mesh reference(s)</summary>
                <ul className="mono-list">
                  {last.missingMeshes.slice(0, 20).map((m) => (
                    <li key={m}>{m}</li>
                  ))}
                </ul>
              </details>
            )}
          </div>
        </div>
      )}
      <p className="muted small">
        Movable joints between the root and the deepest tip link form the chain. Fixed joints are
        merged; mimic/continuous joints are treated as revolute. Expand xacro files first.
      </p>
    </div>
  );
}

export function RobotPanel() {
  const robotId = useSimStore((s) => s.robot.id);
  return (
    <Panel id="robot" title="Robot" icon="robot">
      <RobotPicker />
      <SubSection id="robot.gripper" title="Gripper" defaultOpen>
        <GripperPicker />
      </SubSection>
      <SubSection id="robot.dh" title="DH parameters">
        <DHEditor key={robotId} />
      </SubSection>
      <SubSection id="robot.urdf" title="Import URDF">
        <UrdfImport />
      </SubSection>
    </Panel>
  );
}
