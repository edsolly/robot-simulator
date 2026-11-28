import {
  Bloom,
  EffectComposer,
  N8AO,
  SMAA,
  ToneMapping,
  Vignette,
} from '@react-three/postprocessing';
import { ToneMappingMode } from 'postprocessing';
import { useSimStore } from '@state';

/**
 * Post-processing chain: ambient occlusion, subtle bloom on emissive accents,
 * ACES tone mapping, SMAA and a light vignette. Disabled in performance mode,
 * where the renderer's built-in tone mapping and MSAA take over.
 */
export function Effects() {
  const performance = useSimStore((s) => s.view.performance);
  const reach = useSimStore((s) => s.robot.meta.reach);
  if (performance) return null;
  const span = Math.max(reach, 0.3);
  return (
    <EffectComposer multisampling={0}>
      <N8AO
        aoRadius={span * 0.22}
        distanceFalloff={0.6}
        intensity={2.2}
        quality="medium"
        halfRes
        depthAwareUpsampling
      />
      <Bloom
        mipmapBlur
        luminanceThreshold={0.9}
        luminanceSmoothing={0.2}
        intensity={0.35}
        radius={0.6}
      />
      <ToneMapping mode={ToneMappingMode.ACES_FILMIC} />
      <SMAA />
      <Vignette eskil={false} offset={0.25} darkness={0.55} />
    </EffectComposer>
  );
}
