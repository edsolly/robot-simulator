/**
 * Scene / program persistence, CSV export and screenshots, wired to the store.
 * Every function throws an Error with a user-facing message on failure.
 */
import {
  parseProgram,
  parseSceneFile,
  serializeProgram,
  serializeScene,
  trajectoryToCSV,
} from '@core';
import { useSimStore } from '@state';
import { downloadDataUrl, downloadText, fileStem, openTextFile, timestamp } from './files';

const SCENE_ACCEPT = '.json,.scene.json,application/json';
const PROGRAM_ACCEPT = '.json,.program.json,application/json';

const message = (err: unknown): string => (err instanceof Error ? err.message : String(err));

/** Downloads the current scene as JSON and returns the file name. */
export function saveScene(): string {
  const s = useSimStore.getState();
  const text = serializeScene(s.exportScene());
  const name = `${fileStem(s.program.name, 'scene')}.scene.json`;
  downloadText(text, name, 'application/json');
  return name;
}

/** Parses scene JSON text and loads it into the store. */
export function loadSceneText(text: string): void {
  let scene;
  try {
    scene = parseSceneFile(text);
  } catch (err) {
    throw new Error(`Invalid scene file: ${message(err)}`, { cause: err });
  }
  try {
    useSimStore.getState().loadScene(scene);
  } catch (err) {
    throw new Error(`Could not load scene: ${message(err)}`, { cause: err });
  }
}

/** Opens a scene file picker; resolves with the file name, or null if cancelled. */
export async function openScene(): Promise<string | null> {
  const file = await openTextFile(SCENE_ACCEPT);
  if (!file) return null;
  loadSceneText(file.text);
  return file.name;
}

/** Downloads the current program as JSON and returns the file name. */
export function saveProgram(): string {
  const { program } = useSimStore.getState();
  const name = `${fileStem(program.name, 'program')}.program.json`;
  downloadText(serializeProgram(program), name, 'application/json');
  return name;
}

/** Parses program JSON text, checks it matches the current robot and loads it. */
export function loadProgramText(text: string): void {
  let program;
  try {
    program = parseProgram(text);
  } catch (err) {
    throw new Error(`Invalid program file: ${message(err)}`, { cause: err });
  }
  const { robot, setProgram } = useSimStore.getState();
  const dof = robot.joints.length;
  if (program.start.length !== dof) {
    throw new Error(
      `Program was taught on a ${program.start.length}-axis robot; ${robot.name} has ${dof} axes.`,
    );
  }
  for (const move of program.moves) {
    if (move.type === 'wait' || move.type === 'gripper') continue;
    const points = move.type === 'circular' ? [move.via, move.target] : [move.target];
    if (points.some((p) => p.q.length !== dof)) {
      throw new Error(`Move "${move.label ?? move.id}" does not match the robot's ${dof} axes.`);
    }
  }
  setProgram(program);
}

export async function openProgram(): Promise<string | null> {
  const file = await openTextFile(PROGRAM_ACCEPT);
  if (!file) return null;
  loadProgramText(file.text);
  return file.name;
}

/** Downloads the planned trajectory as CSV. Throws when there is nothing to export. */
export function exportTrajectoryCSV(): string {
  const { plan, robot, program } = useSimStore.getState();
  const traj = plan?.trajectory;
  if (!traj) throw new Error('No planned trajectory to export. Add moves to the program first.');
  const csv = trajectoryToCSV(
    traj,
    robot.joints.map((j) => j.name),
  );
  const name = `${fileStem(program.name, 'trajectory')}-trajectory.csv`;
  downloadText(csv, name, 'text/csv');
  return name;
}

/** Captures the 3D view as a PNG download. */
export function saveScreenshot(): string {
  const { captureScreenshot, robot } = useSimStore.getState();
  if (!captureScreenshot) throw new Error('The 3D view is not ready for a screenshot yet.');
  const dataUrl = captureScreenshot();
  if (!dataUrl.startsWith('data:image')) throw new Error('Screenshot capture failed.');
  const name = `${fileStem(robot.name, 'robot')}-${timestamp()}.png`;
  downloadDataUrl(dataUrl, name);
  return name;
}
