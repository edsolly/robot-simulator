/**
 * Store wiring for attaching and detaching grippers: mountGripper keeps the
 * pose, obstacles and program, and scene export / load records the gripper.
 */
import { beforeEach, describe, expect, it } from 'vitest';
import { getBuiltinRobot, getGripperPreset, parseSceneFile, serializeScene } from '@core';
import type { GripperSpec, RobotModel } from '@core';
import { useSimStore } from '@state';

const robot = (id: string): RobotModel => {
  const m = getBuiltinRobot(id);
  if (!m) throw new Error(id);
  return m;
};
const preset = (id: string): GripperSpec => {
  const p = getGripperPreset(id);
  if (!p) throw new Error(id);
  return p.spec;
};

describe('mountGripper', () => {
  beforeEach(() => useSimStore.getState().setRobot(robot('kestrel-c6')));

  it('mounts on a bare arm, keeping the pose, obstacles and program', () => {
    const s = useSimStore.getState();
    const q = s.robot.home.map((v, i) => v + 0.1 * (i + 1));
    s.setQ(q);
    const partId = s.addObstacle('box', { grabbable: true });
    s.addWaypointFromCurrent('joint');
    const program = useSimStore.getState().program;
    s.mountGripper(preset('vacuum-l'));
    const after = useSimStore.getState();
    expect(after.robot.gripper).toEqual(preset('vacuum-l'));
    expect(after.robotIsBuiltin).toBe(true);
    expect(after.q.map((v) => +v.toFixed(9))).toEqual(q.map((v) => +v.toFixed(9)));
    expect(after.obstacles.some((o) => o.id === partId)).toBe(true);
    expect(after.program).toBe(program);
    expect(after.plan).not.toBeNull();
    expect(after.gripper).toEqual({ opening: 1, command: 'open' });
    // FK follows the new tool.
    expect(after.fk.tcp).not.toEqual(s.fk.tcp);
  });

  it('exports the gripper with a built-in id and loads it back', () => {
    useSimStore.getState().mountGripper(preset('parallel-l'));
    const text = serializeScene(useSimStore.getState().exportScene());
    const file = parseSceneFile(text);
    expect(file.robot).toEqual({ builtin: 'kestrel-c6', gripper: preset('parallel-l') });
    useSimStore.getState().setRobot(robot('corvid-p6'));
    useSimStore.getState().loadScene(file);
    const s = useSimStore.getState();
    expect(s.robot.id).toBe('kestrel-c6');
    expect(s.robot.gripper).toEqual(preset('parallel-l'));
    expect(s.robotIsBuiltin).toBe(true);
  });

  it('removing the Finch claw exports gripper: null; the default claw exports no gripper key', () => {
    const s = useSimStore.getState();
    s.setRobot(robot('finch-f5'));
    expect(useSimStore.getState().exportScene().robot).toEqual({ builtin: 'finch-f5' });
    s.mountGripper(null);
    expect(useSimStore.getState().robot.gripper).toBeUndefined();
    expect(useSimStore.getState().exportScene().robot).toEqual({
      builtin: 'finch-f5',
      gripper: null,
    });
    s.mountGripper(preset('claw-s'));
    expect(useSimStore.getState().exportScene().robot).toEqual({ builtin: 'finch-f5' });
  });

  it('mounting the same gripper again is a no-op', () => {
    const s = useSimStore.getState();
    s.mountGripper(preset('claw-l'));
    const model = useSimStore.getState().robot;
    s.mountGripper({ ...preset('claw-l') });
    expect(useSimStore.getState().robot).toBe(model);
  });

  it('drops a manually held part where it is when the gripper is swapped', () => {
    const s = useSimStore.getState();
    s.setRobot(robot('finch-f5'));
    const tcp = useSimStore.getState().fk.tcp;
    const id = s.addObstacle('box', { grabbable: true });
    s.updateObstacle(id, {
      shape: { kind: 'box', halfExtents: [0.015, 0.015, 0.015] },
      pose: { position: [tcp[12] ?? 0, tcp[13] ?? 0, tcp[14] ?? 0], quaternion: [0, 0, 0, 1] },
    });
    s.setGripper('close');
    for (let i = 0; i < 100 && !useSimStore.getState().grasp; i++) s.tick(0.02);
    expect(useSimStore.getState().grasp?.obstacleId).toBe(id);
    s.jog(2, 1, 4, 'base');
    const carried = useSimStore.getState().liveObstacles.find((o) => o.id === id)?.pose;
    s.mountGripper(preset('vacuum-s'));
    const after = useSimStore.getState();
    expect(after.grasp).toBeNull();
    expect(after.obstacles.find((o) => o.id === id)?.pose).toEqual(carried);
  });
});
