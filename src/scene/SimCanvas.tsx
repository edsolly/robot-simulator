import { useEffect, useState } from 'react';
import { Canvas, useFrame, useThree } from '@react-three/fiber';
import { PerformanceMonitor } from '@react-three/drei';
import { ACESFilmicToneMapping, SRGBColorSpace } from 'three';
import { useSimStore } from '@state';
import { CameraRig } from './CameraRig';
import { Effects } from './Effects';
import { pointerOnGizmo } from './interaction';
import { COLORS } from './materials';
import { CollisionShapes } from './overlays/CollisionShapes';
import { JointFrames } from './overlays/JointFrames';
import { ManipulabilityEllipsoid, SingularityCue } from './overlays/Manipulability';
import { Obstacles } from './overlays/Obstacles';
import { Trail } from './overlays/Trail';
import { WorkspaceCloud } from './overlays/WorkspaceCloud';
import { RobotView } from './robot/RobotView';
import { Backdrop, Floor, Lighting } from './Studio';
import { TcpGizmo } from './TcpGizmo';
import { WorldFrame } from './WorldFrame';
import { OVERLAY_LAYER } from './layers';

/** Advances playback once per frame and registers the screenshot callback. */
function Driver() {
  const gl = useThree((s) => s.gl);
  const advance = useThree((s) => s.advance);

  useFrame((_, delta) => {
    useSimStore.getState().tick(Math.min(Math.max(delta, 0), 0.1));
  }, -10);

  useEffect(() => {
    const { registerScreenshot } = useSimStore.getState();
    registerScreenshot(() => {
      // Render synchronously so the drawing buffer is still valid when read.
      advance(performance.now(), true);
      return gl.domElement.toDataURL('image/png');
    });
    return () => registerScreenshot(null);
  }, [gl, advance]);

  return null;
}

function SceneContent() {
  const view = useSimStore((s) => s.view);
  return (
    <>
      <Driver />
      <Backdrop />
      <Lighting />
      <Floor />
      <WorldFrame>
        <RobotView />
        <CollisionShapes showWire={view.collisionShapes} />
        {view.frames && <JointFrames />}
        {view.trail && <Trail />}
        {view.ellipsoid && <ManipulabilityEllipsoid />}
        <SingularityCue />
        {view.workspace && <WorkspaceCloud />}
        <Obstacles />
        <TcpGizmo />
      </WorldFrame>
      <CameraRig />
      <Effects />
    </>
  );
}

const STRETCH_CSS = '.sim-canvas canvas{width:100%!important;height:100%!important}';

const MAX_DPR = typeof window === 'undefined' ? 1 : Math.min(window.devicePixelRatio || 1, 2);

/**
 * The 3D viewport. Fills its parent; all simulation state comes from the
 * shared store and per-frame data is read imperatively inside useFrame.
 */
export function SimCanvas() {
  const perfMode = useSimStore((s) => s.view.performance);
  const [quality, setQuality] = useState(1);
  const dpr = perfMode ? 1 : Math.max(1, Math.round((1 + (MAX_DPR - 1) * quality) * 4) / 4);

  return (
    <div
      className="sim-canvas"
      style={{ position: 'relative', width: '100%', height: '100%', background: COLORS.background }}
    >
      {/* Keep the canvas stretched to the container even before a resize is observed. */}
      <style>{STRETCH_CSS}</style>
      <Canvas
        shadows="percentage"
        dpr={dpr}
        gl={{
          antialias: true,
          powerPreference: 'high-performance',
          preserveDrawingBuffer: false,
          alpha: false,
        }}
        camera={{ fov: 38, near: 0.01, far: 200, position: [2.4, 1.6, 2.2] }}
        onCreated={({ gl, camera }) => {
          camera.layers.enable(OVERLAY_LAYER);
          gl.toneMapping = ACESFilmicToneMapping;
          gl.toneMappingExposure = 1;
          gl.outputColorSpace = SRGBColorSpace;
        }}
        onPointerMissed={() => {
          const s = useSimStore.getState();
          if (s.selectedObstacleId !== null && !pointerOnGizmo()) s.selectObstacle(null);
        }}
      >
        <PerformanceMonitor
          factor={1}
          flipflops={3}
          onChange={({ factor }) => setQuality(factor)}
          onFallback={() => setQuality(0)}
        />
        <SceneContent />
      </Canvas>
    </div>
  );
}
