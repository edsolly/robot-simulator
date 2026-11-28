import { memo } from 'react';
import { mat4FromQuat, mat4FromRPY, quatFromMat4, rpyFromMat4 } from '@core';
import type { Obstacle, Shape, Vec3 } from '@core';
import { useSimStore } from '@state';
import type { ObstacleKind } from '@state';
import { Icon } from '../components/Icon';
import type { IconName } from '../components/Icon';
import { Badge, Button, Empty, IconButton, NumberField, TextField } from '../components/controls';
import { Panel } from '../components/Panel';
import { DEG2RAD, M2MM, MM2M, RAD2DEG } from '../format';

const KIND_ICON: Record<ObstacleKind, IconName> = {
  box: 'box',
  sphere: 'sphere',
  cylinder: 'cylinder',
  capsule: 'capsule',
};

const KINDS: ObstacleKind[] = ['box', 'sphere', 'cylinder', 'capsule'];

function Vec3Fields({
  label,
  value,
  unit,
  digits,
  step,
  min,
  onCommit,
}: {
  label: string;
  value: Vec3;
  unit: string;
  digits: number;
  step: number;
  min?: number;
  onCommit: (v: Vec3) => void;
}) {
  const axes = ['X', 'Y', 'Z'] as const;
  return (
    <div className="vec3">
      <span className="field-label">{label}</span>
      {axes.map((a, i) => (
        <NumberField
          key={a}
          label={`${label} ${a} (${unit})`}
          tip={a}
          value={value[i]!}
          unit={i === 2 ? unit : undefined}
          digits={digits}
          step={step}
          min={min}
          onCommit={(v) => {
            const next: Vec3 = [...value];
            next[i] = v;
            onCommit(next);
          }}
        />
      ))}
    </div>
  );
}

function ShapeFields({ shape, onChange }: { shape: Shape; onChange: (s: Shape) => void }) {
  switch (shape.kind) {
    case 'box':
      return (
        <Vec3Fields
          label="Size"
          unit="mm"
          digits={0}
          step={10}
          min={1}
          value={[
            shape.halfExtents[0] * 2 * M2MM,
            shape.halfExtents[1] * 2 * M2MM,
            shape.halfExtents[2] * 2 * M2MM,
          ]}
          onCommit={(v) =>
            onChange({
              kind: 'box',
              halfExtents: [(v[0] / 2) * MM2M, (v[1] / 2) * MM2M, (v[2] / 2) * MM2M],
            })
          }
        />
      );
    case 'sphere':
      return (
        <div className="vec3">
          <span className="field-label">Radius</span>
          <NumberField
            label="Sphere radius (mm)"
            value={shape.radius * M2MM}
            unit="mm"
            digits={0}
            step={5}
            min={1}
            onCommit={(v) => onChange({ kind: 'sphere', radius: v * MM2M })}
          />
        </div>
      );
    case 'cylinder':
    case 'capsule':
      return (
        <div className="vec3">
          <span className="field-label">R / L</span>
          <NumberField
            label={`${shape.kind} radius (mm)`}
            tip="Radius"
            value={shape.radius * M2MM}
            unit="mm"
            digits={0}
            step={5}
            min={1}
            onCommit={(v) => onChange({ ...shape, radius: v * MM2M })}
          />
          <NumberField
            label={`${shape.kind} length (mm)`}
            tip={shape.kind === 'capsule' ? 'Length of the straight section' : 'Length'}
            value={shape.halfHeight * 2 * M2MM}
            unit="mm"
            digits={0}
            step={10}
            min={1}
            onCommit={(v) => onChange({ ...shape, halfHeight: (v / 2) * MM2M })}
          />
        </div>
      );
  }
}

function ObstacleEditor({ obstacle }: { obstacle: Obstacle }) {
  const update = useSimStore((s) => s.updateObstacle);
  const p = obstacle.pose.position;
  const rpy = rpyFromMat4(mat4FromQuat(obstacle.pose.quaternion));
  return (
    <div className="obstacle-editor" onClick={(e) => e.stopPropagation()}>
      <div className="vec3">
        <span className="field-label">Name</span>
        <TextField
          className="grow"
          label="Obstacle name"
          value={obstacle.name}
          onCommit={(name) => update(obstacle.id, { name: name.trim() || obstacle.name })}
        />
      </div>
      <Vec3Fields
        label="Position"
        unit="mm"
        digits={0}
        step={10}
        value={[p[0] * M2MM, p[1] * M2MM, p[2] * M2MM]}
        onCommit={(v) =>
          update(obstacle.id, {
            pose: { ...obstacle.pose, position: [v[0] * MM2M, v[1] * MM2M, v[2] * MM2M] },
          })
        }
      />
      <Vec3Fields
        label="Rotation"
        unit="°"
        digits={1}
        step={5}
        value={[rpy[0] * RAD2DEG, rpy[1] * RAD2DEG, rpy[2] * RAD2DEG]}
        onCommit={(v) =>
          update(obstacle.id, {
            pose: {
              ...obstacle.pose,
              quaternion: quatFromMat4(
                mat4FromRPY([v[0] * DEG2RAD, v[1] * DEG2RAD, v[2] * DEG2RAD]),
              ),
            },
          })
        }
      />
      <ShapeFields shape={obstacle.shape} onChange={(shape) => update(obstacle.id, { shape })} />
    </div>
  );
}

const ObstacleRow = memo(function ObstacleRow({
  obstacle,
  selected,
}: {
  obstacle: Obstacle;
  selected: boolean;
}) {
  const colliding = useSimStore((s) => s.collision.obstacles[obstacle.id] === true);
  const select = useSimStore((s) => s.selectObstacle);
  const remove = useSimStore((s) => s.removeObstacle);
  return (
    <li className={`obstacle ${selected ? 'is-selected' : ''} ${colliding ? 'is-colliding' : ''}`}>
      <div className="obstacle-row">
        <button
          type="button"
          className="obstacle-main"
          aria-expanded={selected}
          onClick={() => select(selected ? null : obstacle.id)}
        >
          <Icon name={KIND_ICON[obstacle.shape.kind]} size={14} />
          <span className="obstacle-name">{obstacle.name}</span>
          {colliding ? (
            <Badge tone="danger" icon="alert">
              contact
            </Badge>
          ) : (
            <Badge tone="ok">clear</Badge>
          )}
        </button>
        <IconButton
          icon="trash"
          size="sm"
          variant="ghost"
          label={`Delete ${obstacle.name}`}
          onClick={() => remove(obstacle.id)}
        />
      </div>
      {selected && <ObstacleEditor obstacle={obstacle} />}
    </li>
  );
});

function ObstacleBadge() {
  const count = useSimStore((s) => s.obstacles.length);
  const hits = useSimStore((s) => Object.values(s.collision.obstacles).filter(Boolean).length);
  if (count === 0) return null;
  return (
    <span className={`panel-badge mono ${hits > 0 ? 'is-danger' : ''}`}>
      {hits > 0 ? `${hits}/${count} hit` : count}
    </span>
  );
}

export function ObstaclesPanel() {
  const obstacles = useSimStore((s) => s.obstacles);
  const selectedId = useSimStore((s) => s.selectedObstacleId);
  const add = useSimStore((s) => s.addObstacle);
  return (
    <Panel
      id="obstacles"
      title="Obstacles"
      icon="cube"
      defaultOpen={false}
      badge={<ObstacleBadge />}
    >
      <div className="add-moves" role="group" aria-label="Add obstacle">
        {KINDS.map((k) => (
          <Button key={k} size="sm" icon={KIND_ICON[k]} onClick={() => add(k)} tip={`Add a ${k}`}>
            {k[0]!.toUpperCase() + k.slice(1)}
          </Button>
        ))}
      </div>
      {obstacles.length === 0 ? (
        <Empty>
          No obstacles. Add primitives to test collision checking; drag them with the gizmo when
          selected.
        </Empty>
      ) : (
        <ul className="obstacle-list">
          {obstacles.map((o) => (
            <ObstacleRow key={o.id} obstacle={o} selected={o.id === selectedId} />
          ))}
        </ul>
      )}
    </Panel>
  );
}
