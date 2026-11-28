import { memo } from 'react';
import type { CSSProperties } from 'react';
import { useSimStore } from '@state';
import type { JogFrame } from '@state';
import { HoldButton } from '../components/HoldButton';
import { Icon } from '../components/Icon';
import { Button, NumberField, Segmented } from '../components/controls';
import { Group, Panel } from '../components/Panel';
import { fmt, jointUnitOf, limitProximity, MM2M, M2MM, DEG2RAD, RAD2DEG } from '../format';

/** One joint: slider + numeric input. Subscribes only to its own joint value. */
const JointRow = memo(function JointRow({ index }: { index: number }) {
  const joint = useSimStore((s) => s.robot.joints[index]);
  const value = useSimStore((s) => s.q[index] ?? 0);
  const selected = useSimStore((s) => s.selectedJoint === index);
  const colliding = useSimStore((s) => s.collision.links[index + 1] === true);
  const setJoint = useSimStore((s) => s.setJoint);
  const select = useSimStore((s) => s.setSelectedJoint);
  if (!joint) return null;

  const u = jointUnitOf(joint);
  const display = value * u.scale;
  const min = joint.limits.min * u.scale;
  const max = joint.limits.max * u.scale;
  const prox = limitProximity(value, joint.limits.min, joint.limits.max);
  const tone = prox > 0.97 ? 'danger' : prox > 0.88 ? 'warn' : 'normal';
  const pct = max > min ? ((display - min) / (max - min)) * 100 : 50;
  const label = `${joint.name} (J${index + 1})`;

  return (
    <div
      className={`joint-row tone-${tone} ${selected ? 'is-selected' : ''}`}
      onPointerDown={() => select(index)}
      onFocus={() => select(index)}
    >
      <div className="joint-head">
        <span className="joint-index" data-tip={`Select with key ${index + 1}`}>
          J{index + 1}
        </span>
        <span className="joint-name" title={joint.name}>
          {joint.name}
        </span>
        {colliding && <Icon name="alert" size={12} className="joint-collide" />}
        <span className="joint-range mono">
          {fmt(min, 0)} … {fmt(max, 0)}
          {u.unit === '°' ? '°' : ` ${u.unit}`}
        </span>
        <NumberField
          className="joint-input"
          label={`${label} position (${u.unit === '°' ? 'degrees' : 'millimetres'})`}
          value={display}
          unit={u.unit}
          step={u.step}
          digits={u.digits}
          min={min}
          max={max}
          tone={tone}
          onCommit={(v) => setJoint(index, v / u.scale)}
        />
      </div>
      <input
        type="range"
        className="slider"
        aria-label={`${label} slider`}
        min={min}
        max={max}
        step={u.unit === '°' ? 0.1 : 0.5}
        value={display}
        style={{ '--pct': `${pct}%` } as CSSProperties}
        onChange={(e) => setJoint(index, Number(e.target.value) / u.scale)}
      />
    </div>
  );
});

const LINEAR_STEPS_MM = [0.1, 1, 5, 10, 50];
const ANGULAR_STEPS_DEG = [0.1, 1, 5, 10, 30];
const CART_AXES = ['X', 'Y', 'Z', 'Rx', 'Ry', 'Rz'] as const;

const closest = (values: number[], v: number) =>
  values.reduce((best, x) => (Math.abs(x - v) < Math.abs(best - v) ? x : best), values[0]!);

function JogControls() {
  const frame = useSimStore((s) => s.jogFrame);
  const step = useSimStore((s) => s.jogStep);
  const dof = useSimStore((s) => s.robot.joints.length);
  const setFrame = useSimStore((s) => s.setJogFrame);
  const setStep = useSimStore((s) => s.setJogStep);
  const jog = useSimStore((s) => s.jog);

  const linMm = closest(LINEAR_STEPS_MM, step.linear * M2MM);
  const angDeg = closest(ANGULAR_STEPS_DEG, step.angular * RAD2DEG);
  const axes =
    frame === 'joint'
      ? Array.from({ length: dof }, (_, i) => ({ axis: i, label: `J${i + 1}` }))
      : CART_AXES.map((label, axis) => ({ axis, label }));

  return (
    <Group title="Jog">
      <Segmented<JogFrame>
        label="Jog frame"
        value={frame}
        onChange={setFrame}
        className="full"
        options={[
          { value: 'joint', label: 'Joint', tip: 'Move individual joints' },
          { value: 'base', label: 'Base', tip: 'Cartesian jog in the robot base frame' },
          { value: 'tool', label: 'Tool', tip: 'Cartesian jog in the tool (TCP) frame' },
        ]}
      />
      <div className="jog-steps">
        <span className="muted small">Step</span>
        <Segmented
          label="Linear step (mm)"
          size="sm"
          value={String(linMm)}
          onChange={(v) => setStep({ linear: Number(v) * MM2M })}
          options={LINEAR_STEPS_MM.map((v) => ({
            value: String(v),
            label: `${v}`,
            tip: `${v} mm`,
          }))}
        />
        <span className="muted small">mm</span>
      </div>
      <div className="jog-steps">
        <span className="muted small" aria-hidden="true">
          &nbsp;
        </span>
        <Segmented
          label="Angular step (degrees)"
          size="sm"
          value={String(angDeg)}
          onChange={(v) => setStep({ angular: Number(v) * DEG2RAD })}
          options={ANGULAR_STEPS_DEG.map((v) => ({
            value: String(v),
            label: `${v}`,
            tip: `${v}°`,
          }))}
        />
        <span className="muted small">deg</span>
      </div>
      <div className="jog-grid">
        {axes.map(({ axis, label }) => (
          <div className="jog-axis" key={label}>
            <HoldButton
              label={`Jog ${label} negative`}
              tip={`${label} − (hold to repeat)`}
              onFire={() => jog(axis, -1)}
            >
              <Icon name="minus" size={13} />
            </HoldButton>
            <span className="jog-label mono">{label}</span>
            <HoldButton
              label={`Jog ${label} positive`}
              tip={`${label} + (hold to repeat)`}
              onFire={() => jog(axis, 1)}
            >
              <Icon name="plus" size={13} />
            </HoldButton>
          </div>
        ))}
      </div>
    </Group>
  );
}

export function JointsPanel() {
  const dof = useSimStore((s) => s.robot.joints.length);
  const goHome = useSimStore((s) => s.goHome);
  return (
    <Panel
      id="joints"
      title="Joints"
      icon="sliders"
      actions={
        <Button size="sm" variant="ghost" icon="home" onClick={goHome} tip="Go to home pose (H)">
          Home
        </Button>
      }
    >
      <div className="joint-list">
        {Array.from({ length: dof }, (_, i) => (
          <JointRow key={i} index={i} />
        ))}
      </div>
      <JogControls />
    </Panel>
  );
}
