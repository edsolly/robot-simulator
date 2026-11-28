/** User-facing commands (shared by menus, buttons and shortcuts) with toast feedback. */
import { useSimStore } from '@state';
import {
  exportTrajectoryCSV,
  openProgram,
  openScene,
  saveProgram,
  saveScene,
  saveScreenshot,
} from '../io';
import { toast } from './uiStore';

const run = (fn: () => string, ok: (name: string) => string, failPrefix: string) => {
  try {
    toast.success(ok(fn()));
  } catch (err) {
    toast.fromError(err, failPrefix);
  }
};

const runAsync = async (
  fn: () => Promise<string | null>,
  ok: (name: string) => string,
  failPrefix: string,
) => {
  try {
    const name = await fn();
    if (name) toast.success(ok(name));
  } catch (err) {
    toast.fromError(err, failPrefix);
  }
};

export const commands = {
  saveScene: () => run(saveScene, (n) => `Scene saved as ${n}`, 'Could not save scene'),
  openScene: () => runAsync(openScene, (n) => `Loaded scene ${n}`, 'Could not open scene'),
  saveProgram: () => run(saveProgram, (n) => `Program saved as ${n}`, 'Could not save program'),
  openProgram: () => runAsync(openProgram, (n) => `Loaded program ${n}`, 'Could not open program'),
  exportCSV: () =>
    run(exportTrajectoryCSV, (n) => `Trajectory exported as ${n}`, 'CSV export failed'),
  screenshot: () => run(saveScreenshot, (n) => `Screenshot saved as ${n}`, 'Screenshot failed'),
  togglePlay: () => {
    const s = useSimStore.getState();
    if (s.playback.status === 'playing') {
      s.pause();
      return;
    }
    if (s.program.moves.length === 0) {
      toast.info('The program is empty', 'Teach a few moves in the Program panel first.');
      return;
    }
    s.play();
    const after = useSimStore.getState();
    if (after.playback.status !== 'playing') {
      toast.warning(
        'Program cannot be played',
        'Planning failed — see the issues in the Program panel.',
      );
    }
  },
};

export async function copyText(text: string, what: string): Promise<void> {
  try {
    await navigator.clipboard.writeText(text);
    toast.success(`${what} copied to clipboard`);
  } catch {
    toast.error('Clipboard unavailable', 'The browser blocked clipboard access.');
  }
}
