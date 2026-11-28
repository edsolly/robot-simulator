import { SimCanvas } from './scene';
import { AppShell } from './ui';

/** Composition root: the 3D scene fills the window, the UI overlays it. */
export function App() {
  return <AppShell viewport={<SimCanvas />} />;
}
