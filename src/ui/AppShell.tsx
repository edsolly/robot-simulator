import type { ReactNode } from 'react';

// SCAFFOLD — replaced by the ui owner.
export function AppShell({ viewport }: { viewport: ReactNode }) {
  return <div style={{ position: 'fixed', inset: 0 }}>{viewport}</div>;
}
