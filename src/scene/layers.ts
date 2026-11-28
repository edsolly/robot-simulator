import type { Object3D, Raycaster } from 'three';

/**
 * Layer for helper visuals (overlays, gizmos). The main camera renders it,
 * but the contact-shadow and shadow-map cameras only see layer 0, so helpers
 * never cast shadows onto the floor.
 */
export const OVERLAY_LAYER = 1;

/** Moves an object and its descendants onto the overlay layer. */
export function toOverlayLayer<T extends Object3D>(root: T): T {
  root.traverse((o) => o.layers.set(OVERLAY_LAYER));
  return root;
}

/**
 * Moves a transform-controls instance onto the overlay layer and lets its
 * internal picking raycaster see that layer. Safe to call repeatedly.
 */
export function gizmoToOverlayLayer(controls: Object3D | null): void {
  if (!controls || controls.userData.overlayLayer === true) return;
  toOverlayLayer(controls);
  const picker = (controls as unknown as { raycaster?: Raycaster }).raycaster;
  picker?.layers.enable(OVERLAY_LAYER);
  controls.userData.overlayLayer = true;
}
