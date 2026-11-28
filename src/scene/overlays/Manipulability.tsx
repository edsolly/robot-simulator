import { useEffect, useMemo } from 'react';
import { useFrame } from '@react-three/fiber';
import {
  AdditiveBlending,
  Color,
  DoubleSide,
  Group,
  Mesh,
  MeshBasicMaterial,
  MeshPhysicalMaterial,
  Quaternion,
  RingGeometry,
  SphereGeometry,
  Vector3,
} from 'three';
import { useSimStore } from '@state';
import { COLORS } from '../materials';
import { toOverlayLayer } from '../layers';

const OK = new Color(COLORS.ok);
const WARN = new Color(COLORS.warn);
const BAD = new Color(COLORS.bad);

/** Green → amber → red as severity goes 0 → 1. */
function severityColor(severity: number, out: Color): Color {
  const s = Math.min(1, Math.max(0, severity));
  return s < 0.5 ? out.copy(OK).lerp(WARN, s * 2) : out.copy(WARN).lerp(BAD, (s - 0.5) * 2);
}

/** Display scale from ellipsoid radii (m per rad) to metres on screen. */
const ELLIPSOID_SCALE = 0.13;
const MIN_RADIUS = 0.003;

/**
 * Translational manipulability ellipsoid at the TCP, tinted by singularity
 * severity, with a translucent shell and a faint wireframe for shape cues.
 */
export function ManipulabilityEllipsoid() {
  const obj = useMemo(() => {
    const geometry = new SphereGeometry(1, 48, 32);
    const shellMat = new MeshPhysicalMaterial({
      color: COLORS.ok,
      transparent: true,
      opacity: 0.22,
      roughness: 0.2,
      metalness: 0,
      clearcoat: 1,
      depthWrite: false,
      side: DoubleSide,
      emissive: new Color(COLORS.ok),
      emissiveIntensity: 0.25,
    });
    const wireMat = new MeshBasicMaterial({
      color: COLORS.ok,
      wireframe: true,
      transparent: true,
      opacity: 0.18,
      depthWrite: false,
      toneMapped: false,
    });
    const group = new Group();
    group.matrixAutoUpdate = false;
    const shell = new Mesh(geometry, shellMat);
    const wire = new Mesh(new SphereGeometry(1, 24, 12), wireMat);
    shell.renderOrder = 6;
    wire.renderOrder = 7;
    group.add(shell, wire);
    toOverlayLayer(group);
    return { group, geometry, wire, shellMat, wireMat };
  }, []);

  useEffect(
    () => () => {
      obj.geometry.dispose();
      obj.wire.geometry.dispose();
      obj.shellMat.dispose();
      obj.wireMat.dispose();
    },
    [obj],
  );

  const tmp = useMemo(
    () => ({ a: new Vector3(), b: new Vector3(), c: new Vector3(), color: new Color() }),
    [],
  );

  useFrame(() => {
    const { fk, analysis } = useSimStore.getState();
    const { axes, radii } = analysis.ellipsoid;
    const r = radii.map((v) => Math.max(Math.abs(v) * ELLIPSOID_SCALE, MIN_RADIUS));
    tmp.a
      .set(...axes[0])
      .normalize()
      .multiplyScalar(r[0] ?? MIN_RADIUS);
    tmp.b
      .set(...axes[1])
      .normalize()
      .multiplyScalar(r[1] ?? MIN_RADIUS);
    tmp.c
      .set(...axes[2])
      .normalize()
      .multiplyScalar(r[2] ?? MIN_RADIUS);
    const m = obj.group.matrix;
    m.makeBasis(tmp.a, tmp.b, tmp.c);
    m.setPosition(fk.tcp[12] ?? 0, fk.tcp[13] ?? 0, fk.tcp[14] ?? 0);
    obj.group.matrixWorldNeedsUpdate = true;
    severityColor(analysis.singularity.severity, tmp.color);
    obj.shellMat.color.copy(tmp.color);
    obj.shellMat.emissive.copy(tmp.color);
    obj.wireMat.color.copy(tmp.color);
  });

  return <primitive object={obj.group} />;
}

/**
 * Pulsing camera-facing ring at the TCP shown while the arm is near a
 * singularity; brightness and colour follow the severity.
 */
export function SingularityCue() {
  const reach = useSimStore((s) => s.robot.meta.reach);
  const obj = useMemo(() => {
    const geometry = new RingGeometry(0.82, 1, 64);
    const material = new MeshBasicMaterial({
      color: COLORS.warn,
      transparent: true,
      opacity: 0,
      depthTest: false,
      depthWrite: false,
      blending: AdditiveBlending,
      toneMapped: false,
      side: DoubleSide,
      fog: false,
    });
    const inner = new Mesh(new RingGeometry(0.5, 0.56, 64), material);
    const mesh = new Mesh(geometry, material);
    mesh.renderOrder = 20;
    inner.renderOrder = 20;
    const group = new Group();
    group.add(mesh, inner);
    group.visible = false;
    toOverlayLayer(group);
    return { group, geometry, inner, material, level: 0 };
  }, []);

  useEffect(
    () => () => {
      obj.geometry.dispose();
      obj.inner.geometry.dispose();
      obj.material.dispose();
    },
    [obj],
  );

  const tmp = useMemo(
    () => ({ q: new Quaternion(), pq: new Quaternion(), color: new Color() }),
    [],
  );

  useFrame((state, dt) => {
    const { fk, analysis } = useSimStore.getState();
    const { near, severity } = analysis.singularity;
    const target = near ? Math.max(0.35, severity) : 0;
    obj.level += (target - obj.level) * Math.min(1, dt * 6);
    if (obj.level < 0.01 && !near) {
      obj.group.visible = false;
      return;
    }
    obj.group.visible = true;
    const t = state.clock.elapsedTime;
    const phase = (t * 1.4) % 1;
    const base = Math.max(reach, 0.3) * 0.06;
    obj.group.position.set(fk.tcp[12] ?? 0, fk.tcp[13] ?? 0, fk.tcp[14] ?? 0);
    obj.group.scale.setScalar(base * (1 + phase * 0.8));
    obj.material.opacity = obj.level * (1 - phase) * 0.95;
    severityColor(0.5 + severity * 0.5, tmp.color);
    obj.material.color.copy(tmp.color);
    // Billboard: cancel the parent's world rotation, then face the camera.
    const parent = obj.group.parent;
    if (parent) parent.getWorldQuaternion(tmp.pq).invert();
    else tmp.pq.identity();
    obj.group.quaternion.copy(tmp.pq.multiply(state.camera.getWorldQuaternion(tmp.q)));
  });

  return <primitive object={obj.group} />;
}
