import { useEffect, useMemo } from 'react';
import { useThree } from '@react-three/fiber';
import { ContactShadows, Environment, Grid, Lightformer } from '@react-three/drei';
import { Color, DirectionalLight, Fog, Object3D } from 'three';
import { useSimStore } from '@state';
import { COLORS } from './materials';

/**
 * Studio lighting: an environment map synthesised from Lightformers (no
 * network fetch), a shadow-casting key light sized to the robot's reach, and
 * a soft hemisphere fill.
 */
export function Lighting() {
  const performance = useSimStore((s) => s.view.performance);
  const reach = useSimStore((s) => s.robot.meta.reach);
  const span = Math.max(reach, 0.3);

  const key = useMemo(() => {
    const light = new DirectionalLight('#fff6ec', 2.2);
    light.castShadow = true;
    light.shadow.mapSize.set(2048, 2048);
    light.shadow.bias = -0.0001;
    light.shadow.radius = 5;
    return light;
  }, []);
  const target = useMemo(() => new Object3D(), []);

  useEffect(() => {
    key.target = target;
    key.position.set(span * 1.6, span * 3.2, span * 1.2);
    const cam = key.shadow.camera;
    const r = span * 1.6;
    cam.left = -r;
    cam.right = r;
    cam.top = r;
    cam.bottom = -r;
    cam.near = 0.05;
    cam.far = span * 8;
    cam.updateProjectionMatrix();
    key.shadow.normalBias = span * 0.004;
    key.shadow.needsUpdate = true;
  }, [key, target, span]);

  useEffect(() => {
    key.castShadow = !performance;
  }, [key, performance]);

  return (
    <>
      <primitive object={key} />
      <primitive object={target} />
      <hemisphereLight args={['#dfe8ff', '#1a1c20', 0.35]} />
      <Environment resolution={performance ? 64 : 256} frames={1} environmentIntensity={0.85}>
        {/* Overhead softbox strips */}
        <Lightformer
          form="rect"
          intensity={3}
          position={[0, 5, 0]}
          rotation-x={Math.PI / 2}
          scale={[8, 1.2, 1]}
        />
        <Lightformer
          form="rect"
          intensity={2}
          position={[0, 5, -2.5]}
          rotation-x={Math.PI / 2}
          scale={[8, 0.8, 1]}
        />
        <Lightformer
          form="rect"
          intensity={2}
          position={[0, 5, 2.5]}
          rotation-x={Math.PI / 2}
          scale={[8, 0.8, 1]}
        />
        {/* Side panels for long rim highlights on cylinders */}
        <Lightformer
          form="rect"
          intensity={2.5}
          position={[-6, 1.5, 0]}
          rotation-y={Math.PI / 2}
          scale={[10, 2.5, 1]}
        />
        <Lightformer
          form="rect"
          intensity={1.2}
          position={[6, 1.5, 0]}
          rotation-y={-Math.PI / 2}
          scale={[10, 2.5, 1]}
        />
        {/* Warm key card and cool back ring */}
        <Lightformer
          form="rect"
          color="#ffe2c4"
          intensity={4}
          position={[4, 3, 4]}
          target={[0, 0, 0]}
          scale={[3, 3, 1]}
        />
        <Lightformer
          form="ring"
          color="#9ccfff"
          intensity={3}
          position={[-3, 2, -5]}
          target={[0, 0, 0]}
          scale={2.5}
        />
        {/* Dim floor bounce */}
        <Lightformer
          form="rect"
          color="#3a3f48"
          intensity={0.6}
          position={[0, -2, 0]}
          rotation-x={-Math.PI / 2}
          scale={[20, 20, 1]}
        />
      </Environment>
    </>
  );
}

/** Background colour and distance fog so the floor melts into the backdrop. */
export function Backdrop() {
  const scene = useThree((s) => s.scene);
  const reach = useSimStore((s) => s.robot.meta.reach);
  useEffect(() => {
    const bg = new Color(COLORS.background);
    scene.background = bg;
    const span = Math.max(reach, 0.3);
    scene.fog = new Fog(COLORS.background, span * 5, span * 14);
    return () => {
      scene.background = null;
      scene.fog = null;
    };
  }, [scene, reach]);
  return null;
}

/** Dark matte studio floor with a refined infinite grid (Three.js Y-up). */
export function Floor() {
  const grid = useSimStore((s) => s.view.grid);
  const performance = useSimStore((s) => s.view.performance);
  const reach = useSimStore((s) => s.robot.meta.reach);
  const span = Math.max(reach, 0.3);
  return (
    <group>
      <mesh rotation-x={-Math.PI / 2} receiveShadow position={[0, -0.0005, 0]}>
        <circleGeometry args={[span * 20, 96]} />
        <meshStandardMaterial color={COLORS.floor} roughness={0.92} metalness={0} />
      </mesh>
      {grid && (
        <Grid
          position={[0, 0.0005, 0]}
          args={[10, 10]}
          infiniteGrid
          cellSize={0.25}
          cellThickness={1}
          cellColor={COLORS.gridCell}
          sectionSize={1}
          sectionThickness={1.1}
          sectionColor={COLORS.gridSection}
          fadeDistance={span * 7}
          fadeStrength={1.4}
          followCamera={false}
        />
      )}
      {!performance && (
        <ContactShadows
          position={[0, 0.001, 0]}
          scale={span * 3}
          far={span * 0.6}
          blur={2.4}
          opacity={0.6}
          resolution={512}
          color="#000000"
        />
      )}
    </group>
  );
}
