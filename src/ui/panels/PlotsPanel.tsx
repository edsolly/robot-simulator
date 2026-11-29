import { Fragment, useEffect, useMemo, useRef, useState } from 'react';
import type { Joint, Trajectory } from '@core';
import { useSimStore } from '@state';
import { Empty } from '../components/controls';
import { Panel } from '../components/Panel';
import { fmt, M2MM, RAD2DEG } from '../format';

/** Categorical series colours (validated dark-surface palette), assigned by joint index. */
const JOINT_COLORS = [
  '#338ced',
  '#e76624',
  '#00a888',
  '#d28e05',
  '#e24d8b',
  '#0aac23',
  '#9887ef',
  '#eb6263',
];
const colorOf = (i: number) => JOINT_COLORS[i % JOINT_COLORS.length]!;

type Series = 'q' | 'qd' | 'qdd';

const SERIES: { key: Series; title: string; unit: string; linUnit: string }[] = [
  { key: 'q', title: 'Position', unit: 'deg', linUnit: 'mm' },
  { key: 'qd', title: 'Velocity', unit: 'deg/s', linUnit: 'mm/s' },
  { key: 'qdd', title: 'Acceleration', unit: 'deg/s²', linUnit: 'mm/s²' },
];

const MARGIN = { left: 46, right: 8, top: 8, bottom: 18 };

/** "Nice" tick values covering [min, max]. */
function niceTicks(min: number, max: number, count: number): number[] {
  const span = max - min;
  if (!(span > 0)) return [min];
  const raw = span / count;
  const mag = 10 ** Math.floor(Math.log10(raw));
  const norm = raw / mag;
  const step = (norm < 1.5 ? 1 : norm < 3 ? 2 : norm < 7 ? 5 : 10) * mag;
  const ticks: number[] = [];
  for (let v = Math.ceil(min / step) * step; v <= max + step * 1e-6; v += step) {
    ticks.push(Math.abs(v) < step * 1e-9 ? 0 : v);
  }
  return ticks;
}

const tickLabel = (v: number) => {
  const a = Math.abs(v);
  if (a >= 10000) return v.toExponential(0);
  if (a >= 100 || v === 0) return v.toFixed(0);
  if (a >= 1) return v.toFixed(a >= 10 ? 0 : 1);
  return v.toFixed(2);
};

function cssVar(name: string, fallback: string): string {
  const v = getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  return v || fallback;
}

interface PlotProps {
  traj: Trajectory;
  series: Series;
  title: string;
  unit: string;
  scales: number[];
  hidden: ReadonlySet<number>;
  boundaries: number[];
}

function Plot({ traj, series, title, unit, scales, hidden, boundaries }: PlotProps) {
  const wrapRef = useRef<HTMLDivElement>(null);
  const canvasRef = useRef<HTMLCanvasElement>(null);
  const headRef = useRef<HTMLDivElement>(null);
  const [width, setWidth] = useState(0);
  const [hover, setHover] = useState<{ x: number; index: number } | null>(null);
  const height = 96;

  useEffect(() => {
    const el = wrapRef.current;
    if (!el) return;
    const ro = new ResizeObserver((entries) => {
      const w = Math.floor(entries[0]?.contentRect.width ?? 0);
      setWidth((prev) => (prev === w ? prev : w));
    });
    ro.observe(el);
    return () => ro.disconnect();
  }, []);

  const plotW = Math.max(1, width - MARGIN.left - MARGIN.right);
  const plotH = height - MARGIN.top - MARGIN.bottom;
  const duration = traj.duration || 1;
  const timeToX = (t: number) => MARGIN.left + (t / duration) * plotW;

  // Value range over visible joints.
  const data = traj[series];
  let lo = Infinity;
  let hi = -Infinity;
  for (const row of data) {
    for (let j = 0; j < row.length; j++) {
      if (hidden.has(j)) continue;
      const v = row[j]! * (scales[j] ?? 1);
      if (v < lo) lo = v;
      if (v > hi) hi = v;
    }
  }
  if (!Number.isFinite(lo)) {
    lo = -1;
    hi = 1;
  }
  if (hi - lo < 1e-9) {
    lo -= 1;
    hi += 1;
  }
  const pad = (hi - lo) * 0.08;
  const yMin = lo - pad;
  const yMax = hi + pad;
  const valueToY = (v: number) => MARGIN.top + (1 - (v - yMin) / (yMax - yMin)) * plotH;

  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas || width <= 0) return;
    const dpr = Math.min(window.devicePixelRatio || 1, 3);
    canvas.width = Math.round(width * dpr);
    canvas.height = Math.round(height * dpr);
    canvas.style.width = `${width}px`;
    canvas.style.height = `${height}px`;
    const ctx = canvas.getContext('2d');
    if (!ctx) return;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, width, height);

    const grid = cssVar('--plot-grid', 'rgba(148,163,184,0.12)');
    const axis = cssVar('--plot-axis', 'rgba(148,163,184,0.35)');
    const text = cssVar('--text-3', '#6f7a8a');
    const mono = cssVar('--font-mono', 'monospace');
    ctx.font = `10px ${mono}`;
    ctx.lineWidth = 1;

    // Horizontal grid + y labels.
    ctx.textAlign = 'right';
    ctx.textBaseline = 'middle';
    for (const v of niceTicks(yMin, yMax, 4)) {
      const y = Math.round(valueToY(v)) + 0.5;
      ctx.strokeStyle = v === 0 ? axis : grid;
      ctx.beginPath();
      ctx.moveTo(MARGIN.left, y);
      ctx.lineTo(MARGIN.left + plotW, y);
      ctx.stroke();
      ctx.fillStyle = text;
      ctx.fillText(tickLabel(v), MARGIN.left - 5, y);
    }
    // Time ticks.
    ctx.textAlign = 'center';
    ctx.textBaseline = 'top';
    for (const t of niceTicks(0, duration, Math.max(2, Math.floor(plotW / 60)))) {
      const x = Math.round(timeToX(t)) + 0.5;
      ctx.strokeStyle = grid;
      ctx.beginPath();
      ctx.moveTo(x, MARGIN.top);
      ctx.lineTo(x, MARGIN.top + plotH);
      ctx.stroke();
      ctx.fillStyle = text;
      ctx.fillText(`${tickLabel(t)}s`, x, MARGIN.top + plotH + 4);
    }
    // Move boundaries.
    ctx.setLineDash([2, 3]);
    ctx.strokeStyle = axis;
    for (const b of boundaries) {
      const x = Math.round(timeToX(b)) + 0.5;
      ctx.beginPath();
      ctx.moveTo(x, MARGIN.top);
      ctx.lineTo(x, MARGIN.top + plotH);
      ctx.stroke();
    }
    ctx.setLineDash([]);

    // Series, decimated to ~2 samples per pixel.
    const n = data.length;
    const stride = Math.max(1, Math.floor(n / (plotW * 2)));
    ctx.save();
    ctx.beginPath();
    ctx.rect(MARGIN.left, MARGIN.top, plotW, plotH);
    ctx.clip();
    ctx.lineWidth = 1.6;
    ctx.lineJoin = 'round';
    const dof = data[0]?.length ?? 0;
    for (let j = 0; j < dof; j++) {
      if (hidden.has(j)) continue;
      const s = scales[j] ?? 1;
      ctx.strokeStyle = colorOf(j);
      ctx.beginPath();
      for (let k = 0; k < n; k += stride) {
        const x = timeToX(traj.t[k] ?? 0);
        const y = valueToY((data[k]?.[j] ?? 0) * s);
        if (k === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      }
      const last = n - 1;
      if (last > 0 && last % stride !== 0) {
        ctx.lineTo(timeToX(traj.t[last] ?? duration), valueToY((data[last]?.[j] ?? 0) * s));
      }
      ctx.stroke();
    }
    ctx.restore();
    // The draw closure reads derived values computed from these inputs.
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [traj, series, scales, hidden, boundaries, width, yMin, yMax]);

  // Playhead follows playback.time without re-rendering React.
  useEffect(() => {
    const move = (t: number) => {
      const el = headRef.current;
      if (!el) return;
      el.style.transform = `translateX(${timeToX(Math.min(t, duration))}px)`;
    };
    move(useSimStore.getState().playback.time);
    let last = -1;
    return useSimStore.subscribe((s) => {
      if (s.playback.time !== last) {
        last = s.playback.time;
        move(last);
      }
    });
    // timeToX depends only on width and duration.
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [width, duration]);

  const timeAt = (clientX: number) => {
    const rect = canvasRef.current?.getBoundingClientRect();
    if (!rect) return 0;
    const x = clientX - rect.left - MARGIN.left;
    return Math.max(0, Math.min(duration, (x / plotW) * duration));
  };

  const hoverRow = hover ? data[hover.index] : undefined;

  return (
    <figure className="plot">
      <figcaption className="plot-title">
        {title} <span className="muted">[{unit}]</span>
      </figcaption>
      <div
        ref={wrapRef}
        className="plot-canvas"
        style={{ height }}
        role="slider"
        tabIndex={0}
        aria-label={`${title} plot — click or drag to seek`}
        aria-valuemin={0}
        aria-valuemax={duration}
        aria-valuenow={0}
        onPointerDown={(e) => {
          e.currentTarget.setPointerCapture(e.pointerId);
          useSimStore.getState().seek(timeAt(e.clientX));
        }}
        onPointerMove={(e) => {
          const t = timeAt(e.clientX);
          if (e.buttons & 1) useSimStore.getState().seek(t);
          const index = Math.min(data.length - 1, Math.max(0, Math.round(t / (traj.dt || 1))));
          setHover({ x: timeToX(t), index });
        }}
        onPointerLeave={() => setHover(null)}
        onKeyDown={(e) => {
          if (e.key !== 'ArrowLeft' && e.key !== 'ArrowRight') return;
          e.preventDefault();
          e.stopPropagation();
          const s = useSimStore.getState();
          s.seek(s.playback.time + (e.key === 'ArrowRight' ? 0.1 : -0.1) * (e.shiftKey ? 10 : 1));
        }}
      >
        <canvas ref={canvasRef} />
        <div ref={headRef} className="plot-playhead" style={{ top: MARGIN.top, height: plotH }} />
        {hover && hoverRow && (
          <>
            <div
              className="plot-crosshair"
              style={{ left: hover.x, top: MARGIN.top, height: plotH }}
            />
            <div
              className={`plot-tip ${hover.x > width / 2 ? 'left' : 'right'}`}
              style={{ left: hover.x }}
            >
              <div className="mono">t = {fmt(traj.t[hover.index] ?? 0, 2)} s</div>
              {hoverRow.map((v, j) =>
                hidden.has(j) ? null : (
                  <div key={j} className="plot-tip-row">
                    <span className="swatch" style={{ background: colorOf(j) }} />
                    <span>J{j + 1}</span>
                    <span className="mono">{fmt(v * (scales[j] ?? 1), 1)}</span>
                  </div>
                ),
              )}
            </div>
          </>
        )}
      </div>
    </figure>
  );
}

/** Gripper opening (0 closed … 1 open) over time, with carried-part intervals shaded. */
function GripperStrip({ traj, boundaries }: { traj: Trajectory; boundaries: number[] }) {
  const wrapRef = useRef<HTMLDivElement>(null);
  const canvasRef = useRef<HTMLCanvasElement>(null);
  const headRef = useRef<HTMLDivElement>(null);
  const [width, setWidth] = useState(0);
  const height = 34;
  const top = 3;
  const plotH = height - top - 3;
  const plotW = Math.max(1, width - MARGIN.left - MARGIN.right);
  const duration = traj.duration || 1;
  const names = useSimStore((s) => s.obstacles);

  useEffect(() => {
    const el = wrapRef.current;
    if (!el) return;
    const ro = new ResizeObserver((entries) => {
      const w = Math.floor(entries[0]?.contentRect.width ?? 0);
      setWidth((prev) => (prev === w ? prev : w));
    });
    ro.observe(el);
    return () => ro.disconnect();
  }, []);

  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas || width <= 0) return;
    const dpr = Math.min(window.devicePixelRatio || 1, 3);
    canvas.width = Math.round(width * dpr);
    canvas.height = Math.round(height * dpr);
    canvas.style.width = `${width}px`;
    canvas.style.height = `${height}px`;
    const ctx = canvas.getContext('2d');
    if (!ctx) return;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, width, height);
    const x = (t: number) => MARGIN.left + (t / duration) * plotW;
    const y = (v: number) => top + (1 - v) * plotH;
    const accent = cssVar('--accent', '#5aa9ff');
    const text = cssVar('--text-3', '#6f7a8a');
    const axis = cssVar('--plot-axis', 'rgba(148,163,184,0.35)');

    // Carried-part intervals.
    ctx.fillStyle = 'rgba(90, 169, 255, 0.14)';
    for (const g of traj.grasps) {
      const x0 = x(traj.t[g.startIndex] ?? 0);
      const x1 = x(traj.t[g.endIndex] ?? duration);
      ctx.fillRect(x0, top, Math.max(1, x1 - x0), plotH);
    }
    ctx.setLineDash([2, 3]);
    ctx.strokeStyle = axis;
    for (const b of boundaries) {
      const bx = Math.round(x(b)) + 0.5;
      ctx.beginPath();
      ctx.moveTo(bx, top);
      ctx.lineTo(bx, top + plotH);
      ctx.stroke();
    }
    ctx.setLineDash([]);

    const n = traj.gripper.length;
    const stride = Math.max(1, Math.floor(n / (plotW * 2)));
    ctx.beginPath();
    ctx.moveTo(x(0), y(0));
    for (let k = 0; k < n; k += stride) ctx.lineTo(x(traj.t[k] ?? 0), y(traj.gripper[k] ?? 1));
    if (n > 0) ctx.lineTo(x(traj.t[n - 1] ?? duration), y(traj.gripper[n - 1] ?? 1));
    ctx.lineTo(x(duration), y(0));
    ctx.closePath();
    ctx.fillStyle = 'rgba(90, 169, 255, 0.22)';
    ctx.fill();
    ctx.beginPath();
    for (let k = 0; k < n; k += stride) {
      const px = x(traj.t[k] ?? 0);
      const py = y(traj.gripper[k] ?? 1);
      if (k === 0) ctx.moveTo(px, py);
      else ctx.lineTo(px, py);
    }
    ctx.strokeStyle = accent;
    ctx.lineWidth = 1.5;
    ctx.stroke();

    ctx.fillStyle = text;
    ctx.font = `10px ${cssVar('--font-mono', 'monospace')}`;
    ctx.textAlign = 'right';
    ctx.textBaseline = 'middle';
    ctx.fillText('open', MARGIN.left - 5, y(1) + 4);
    ctx.fillText('shut', MARGIN.left - 5, y(0) - 4);
  }, [traj, boundaries, width, duration, plotW, plotH]);

  useEffect(() => {
    const move = (t: number) => {
      const el = headRef.current;
      if (el)
        el.style.transform = `translateX(${MARGIN.left + (Math.min(t, duration) / duration) * plotW}px)`;
    };
    move(useSimStore.getState().playback.time);
    let last = -1;
    return useSimStore.subscribe((s) => {
      if (s.playback.time !== last) {
        last = s.playback.time;
        move(last);
      }
    });
  }, [duration, plotW]);

  const seekAt = (clientX: number) => {
    const rect = wrapRef.current?.getBoundingClientRect();
    if (!rect) return;
    const t = ((clientX - rect.left - MARGIN.left) / plotW) * duration;
    useSimStore.getState().seek(Math.max(0, Math.min(duration, t)));
  };

  const carried = traj.grasps
    .map((g) => names.find((o) => o.id === g.obstacleId)?.name ?? g.obstacleId)
    .filter((v, i, a) => a.indexOf(v) === i);

  return (
    <figure className="plot plot-strip">
      <figcaption className="plot-title">
        Gripper <span className="muted">[opening]</span>
        {carried.length > 0 && <span className="muted"> · carries {carried.join(', ')}</span>}
      </figcaption>
      <div
        ref={wrapRef}
        className="plot-canvas"
        style={{ height }}
        aria-label="Gripper opening over time — click to seek"
        onPointerDown={(e) => {
          e.currentTarget.setPointerCapture(e.pointerId);
          seekAt(e.clientX);
        }}
        onPointerMove={(e) => {
          if (e.buttons & 1) seekAt(e.clientX);
        }}
      >
        <canvas ref={canvasRef} />
        <div ref={headRef} className="plot-playhead" style={{ top, height: plotH }} />
      </div>
    </figure>
  );
}

function scalesFor(joints: Joint[]): number[] {
  return joints.map((j) => (j.type === 'prismatic' ? M2MM : RAD2DEG));
}

const EMPTY_BOUNDS: number[] = [];

export function PlotsPanel() {
  const traj = useSimStore((s) => s.plan?.trajectory ?? null);
  const joints = useSimStore((s) => s.robot.joints);
  const hasGripper = useSimStore((s) => !!s.robot.gripper);
  const [hidden, setHidden] = useState<ReadonlySet<number>>(() => new Set());
  // Memoised so the plots' draw effects only rerun when their inputs change.
  const scales = useMemo(() => scalesFor(joints), [joints]);
  const bounds = useMemo(
    () => (traj ? traj.segments.slice(0, -1).map((s) => traj.t[s.endIndex] ?? 0) : EMPTY_BOUNDS),
    [traj],
  );

  const anyPrismatic = joints.some((j) => j.type === 'prismatic');
  const allPrismatic = joints.length > 0 && joints.every((j) => j.type === 'prismatic');

  const toggle = (i: number) =>
    setHidden((h) => {
      const next = new Set(h);
      if (next.has(i)) next.delete(i);
      else next.add(i);
      return next;
    });

  return (
    <Panel id="plots" title="Plots" icon="chart" defaultOpen={false}>
      {!traj ? (
        <Empty>Plan a program to see joint position, velocity and acceleration over time.</Empty>
      ) : (
        <>
          <div className="legend" role="group" aria-label="Show or hide joints">
            {joints.map((j, i) => (
              <button
                key={i}
                type="button"
                className={`legend-item ${hidden.has(i) ? 'is-off' : ''}`}
                aria-pressed={!hidden.has(i)}
                data-tip={`${j.name} — click to toggle`}
                onClick={() => toggle(i)}
                onDoubleClick={() =>
                  setHidden(new Set(joints.map((_, k) => k).filter((k) => k !== i)))
                }
              >
                <span className="swatch" style={{ background: colorOf(i) }} />J{i + 1}
              </button>
            ))}
          </div>
          {SERIES.map((s) => (
            <Fragment key={s.key}>
              <Plot
                traj={traj}
                series={s.key}
                title={s.title}
                unit={allPrismatic ? s.linUnit : anyPrismatic ? `${s.unit} | ${s.linUnit}` : s.unit}
                scales={scales}
                hidden={hidden}
                boundaries={bounds}
              />
              {s.key === 'q' && hasGripper && <GripperStrip traj={traj} boundaries={bounds} />}
            </Fragment>
          ))}
          <p className="muted small">
            Click or drag a plot to seek. Double-click a legend entry to solo it.
          </p>
        </>
      )}
    </Panel>
  );
}
