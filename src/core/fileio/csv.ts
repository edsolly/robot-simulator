import type { Trajectory } from '../types';

const clean = (name: string) => name.replace(/[\s,;"]+/g, '_');

const fmt = (v: number) => (Number.isFinite(v) ? String(Number(v.toPrecision(10))) : '');

/**
 * CSV with header `t, q_<name>…, qd_<name>…, qdd_<name>…, tcp_x, tcp_y, tcp_z`
 * and one row per trajectory sample (SI units, radians). Lines end with \n.
 */
export const trajectoryToCSV = (traj: Trajectory, jointNames: string[]): string => {
  const dof = traj.q[0]?.length ?? jointNames.length;
  const names = Array.from({ length: dof }, (_, i) => clean(jointNames[i] ?? `j${i + 1}`));
  const header = [
    't',
    ...names.map((n) => `q_${n}`),
    ...names.map((n) => `qd_${n}`),
    ...names.map((n) => `qdd_${n}`),
    'tcp_x',
    'tcp_y',
    'tcp_z',
  ];
  const lines = [header.join(',')];
  for (let i = 0; i < traj.q.length; i++) {
    const row: number[] = [traj.t[i] ?? i * traj.dt];
    for (let j = 0; j < dof; j++) row.push(traj.q[i]![j]!);
    for (let j = 0; j < dof; j++) row.push(traj.qd[i]![j]!);
    for (let j = 0; j < dof; j++) row.push(traj.qdd[i]![j]!);
    row.push(traj.tcp[3 * i] ?? NaN, traj.tcp[3 * i + 1] ?? NaN, traj.tcp[3 * i + 2] ?? NaN);
    lines.push(row.map(fmt).join(','));
  }
  return lines.join('\n') + '\n';
};
