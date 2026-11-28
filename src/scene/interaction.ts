/**
 * Shared pointer state between gizmos and the canvas: lets a click that lands
 * on a transform gizmo avoid being treated as a click on empty space.
 */

/** Runtime fields of a transform-controls instance (typed private upstream). */
interface GizmoRuntime {
  axis?: string | null;
  dragging?: boolean;
}

const sources = new Set<() => object | null>();

/** Registers a getter for a transform-controls instance; returns an unregister function. */
export function registerGizmo(get: () => object | null): () => void {
  sources.add(get);
  return () => {
    sources.delete(get);
  };
}

/** True while the pointer hovers or drags any registered gizmo. */
export function pointerOnGizmo(): boolean {
  for (const get of sources) {
    const c = get() as GizmoRuntime | null;
    if (c && ((c.axis ?? null) !== null || c.dragging === true)) return true;
  }
  return false;
}
