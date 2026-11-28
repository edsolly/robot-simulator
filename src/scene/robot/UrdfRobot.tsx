import { useEffect, useMemo, useRef, useState } from 'react';
import { useFrame } from '@react-three/fiber';
import { Group, LoadingManager, Matrix4, type Object3D } from 'three';
import URDFLoader, { type URDFRobot } from 'urdf-loader';
import type { JointVector, RobotModel } from '@core';
import { useSimStore, type UrdfAssets } from '@state';
import { LinkShapeRobot } from './LinkShapeRobot';
import { assetUrlModifier, disposeObject, loadUrdfMesh, upgradeUrdfMaterials } from './urdfMeshes';

interface Loaded {
  urdf: URDFRobot;
  /** Pose of the chain's base link relative to the URDF root. */
  baseInRoot: Matrix4;
}

/**
 * Renders a URDF robot with urdf-loader using the user's mesh files. Joint
 * values are applied by name each frame. Falls back to the primitive
 * linkShapes rendering if the URDF or any of its meshes cannot be loaded.
 */
export function UrdfRobot({ robot, assets }: { robot: RobotModel; assets: UrdfAssets | null }) {
  const xml = assets?.xml ?? (robot.source.kind === 'urdf' ? robot.source.xml : '');
  const files = assets?.files;
  const baseLink = robot.source.kind === 'urdf' ? robot.source.baseLink : undefined;
  const [loaded, setLoaded] = useState<Loaded | null>(null);
  const [failed, setFailed] = useState(false);
  const holder = useMemo(() => {
    const g = new Group();
    g.matrixAutoUpdate = false;
    g.name = 'urdf-holder';
    return g;
  }, []);
  const lastQ = useRef<JointVector | null>(null);

  useEffect(() => {
    let cancelled = false;
    const fileMap = files ?? {};
    const manager = new LoadingManager();
    manager.setURLModifier(assetUrlModifier(fileMap));
    const loader = new URDFLoader(manager);
    loader.packages = (pkg: string) => `package://${pkg}`;
    let pending = 0;
    let failures = 0;
    let parsed = false;
    let urdf: URDFRobot | null = null;

    const settle = () => {
      if (cancelled || !parsed || pending > 0 || !urdf) return;
      if (failures > 0) {
        setFailed(true);
        return;
      }
      upgradeUrdfMaterials(urdf);
    };

    loader.loadMeshCb = (path, mgr, material, onDone) => {
      pending++;
      loadUrdfMesh(path, fileMap, mgr, material, (mesh: Object3D | null, err?: Error) => {
        pending--;
        if (!mesh || err) {
          failures++;
          if (err) console.warn(`[scene] URDF mesh failed: ${err.message}`);
          onDone(new Group(), err);
        } else {
          onDone(mesh);
        }
        settle();
      });
    };

    setFailed(false);
    setLoaded(null);
    lastQ.current = null;
    try {
      if (!xml) throw new Error('No URDF source');
      urdf = loader.parse(xml);
    } catch (err) {
      console.warn('[scene] URDF parse failed, using primitive geometry', err);
      setFailed(true);
      return () => {
        cancelled = true;
      };
    }
    parsed = true;
    upgradeUrdfMaterials(urdf);
    urdf.updateMatrixWorld(true);
    const baseObj = baseLink ? urdf.links[baseLink] : undefined;
    const baseInRoot = baseObj
      ? new Matrix4().copy(urdf.matrixWorld).invert().multiply(baseObj.matrixWorld)
      : new Matrix4();
    setLoaded({ urdf, baseInRoot });
    settle();

    const model = urdf;
    return () => {
      cancelled = true;
      disposeObject(model);
    };
  }, [xml, files, baseLink]);

  useEffect(() => {
    if (!loaded || failed) return;
    holder.add(loaded.urdf);
    return () => {
      holder.remove(loaded.urdf);
    };
  }, [holder, loaded, failed]);

  const scratch = useMemo(() => ({ inv: new Matrix4() }), []);
  useFrame(() => {
    if (!loaded || failed) return;
    const s = useSimStore.getState();
    if (s.robot !== robot) return;
    if (s.q !== lastQ.current) {
      lastQ.current = s.q;
      robot.joints.forEach((joint, i) => {
        const v = s.q[i];
        if (v !== undefined) loaded.urdf.joints[joint.name]?.setJointValue(v);
      });
    }
    const base = s.fk.linkFrames[0];
    if (base) {
      scratch.inv.copy(loaded.baseInRoot).invert();
      holder.matrix.fromArray(base).multiply(scratch.inv);
      holder.matrixWorldNeedsUpdate = true;
    }
  });

  if (failed) return <LinkShapeRobot robot={robot} />;
  return <primitive object={holder} />;
}
