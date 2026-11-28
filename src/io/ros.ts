/**
 * ROS 2 bridge over rosbridge_suite (WebSocket). roslib is loaded with a
 * dynamic import so it only ships to users who enable the bridge.
 *
 * - Publishes sensor_msgs/JointState on `ros.stateTopic` at ~30 Hz.
 * - Subscribes to sensor_msgs/JointState on `ros.commandTopic` and applies the
 *   positions with setQ (ignored while a program plays or the gizmo is dragged).
 */
import { sampleTrajectory } from '@core';
import { useSimStore } from '@state';
import type { RosSettings } from '@state';
import type * as RosLib from 'roslib';
import type { Ros, Topic } from 'roslib';

const PUBLISH_PERIOD_MS = 33;
const RETRY_DELAY_MS = 3000;

interface JointStateMsg {
  header: { stamp: { sec: number; nanosec: number }; frame_id: string };
  name: string[];
  position: number[];
  velocity: number[];
  effort: number[];
}

/** Partial view of an incoming JointState; publishers may omit fields. */
interface JointCommandMsg {
  name?: string[];
  position?: number[];
}

type ConnKey = Pick<RosSettings, 'enabled' | 'url' | 'stateTopic' | 'commandTopic'>;

const keyOf = (r: RosSettings): ConnKey => ({
  enabled: r.enabled,
  url: r.url,
  stateTopic: r.stateTopic,
  commandTopic: r.commandTopic,
});

const sameKey = (a: ConnKey, b: ConnKey) =>
  a.enabled === b.enabled &&
  a.url === b.url &&
  a.stateTopic === b.stateTopic &&
  a.commandTopic === b.commandTopic;

function stampNow(): { sec: number; nanosec: number } {
  const ms = Date.now();
  const sec = Math.floor(ms / 1000);
  return { sec, nanosec: Math.round((ms - sec * 1000) * 1e6) };
}

function currentVelocity(dof: number): number[] {
  const { playback, plan } = useSimStore.getState();
  const traj = plan?.trajectory;
  if (playback.status === 'playing' && traj) {
    const qd = sampleTrajectory(traj, playback.time).qd;
    return qd.map((v) => v * playback.speed);
  }
  return new Array<number>(dof).fill(0);
}

/** Maps a JointState command onto the current robot's joint vector. */
export function commandToQ(
  msg: JointCommandMsg,
  jointNames: string[],
  current: number[],
): number[] | null {
  const position = msg.position ?? [];
  const names = msg.name ?? [];
  if (position.length === 0) return null;
  const q = [...current];
  if (names.length === 0) {
    if (position.length !== q.length) return null;
    position.forEach((v, i) => {
      if (Number.isFinite(v)) q[i] = v;
    });
    return q;
  }
  let matched = 0;
  names.forEach((name, k) => {
    const i = jointNames.indexOf(name);
    const v = position[k];
    if (i >= 0 && v !== undefined && Number.isFinite(v)) {
      q[i] = v;
      matched++;
    }
  });
  return matched > 0 ? q : null;
}

/**
 * Starts watching the store's ROS settings and manages the connection.
 * Returns a disposer that disconnects and stops watching.
 */
export function startRosBridge(): () => void {
  let session = 0;
  let ros: Ros | null = null;
  let stateTopic: Topic<JointStateMsg> | null = null;
  let commandTopic: Topic<JointCommandMsg> | null = null;
  let publishTimer: number | undefined;
  let retryTimer: number | undefined;
  let key = keyOf(useSimStore.getState().ros);

  const setRos = (patch: Partial<RosSettings>) => useSimStore.getState().setRos(patch);

  const teardown = () => {
    session++;
    window.clearInterval(publishTimer);
    window.clearTimeout(retryTimer);
    publishTimer = undefined;
    retryTimer = undefined;
    try {
      commandTopic?.unsubscribe();
      stateTopic?.unadvertise();
    } catch {
      // The socket may already be gone; nothing to release.
    }
    commandTopic = null;
    stateTopic = null;
    const r = ros;
    ros = null;
    if (r) {
      r.removeAllListeners();
      try {
        r.close();
      } catch {
        // Ignore errors while closing an already failed socket.
      }
    }
  };

  const publish = () => {
    if (!ros?.isConnected || !stateTopic) return;
    const { robot, q } = useSimStore.getState();
    stateTopic.publish({
      header: { stamp: stampNow(), frame_id: '' },
      name: robot.joints.map((j) => j.name),
      position: [...q],
      velocity: currentVelocity(q.length),
      effort: [],
    });
  };

  const onCommand = (msg: JointCommandMsg) => {
    const s = useSimStore.getState();
    if (s.playback.status === 'playing' || s.dragging) return;
    const q = commandToQ(
      msg,
      s.robot.joints.map((j) => j.name),
      s.q,
    );
    if (q) s.setQ(q);
  };

  const scheduleRetry = (my: number, reason: string) => {
    if (my !== session) return;
    setRos({ status: 'error', error: `${reason} Retrying in ${RETRY_DELAY_MS / 1000} s…` });
    window.clearTimeout(retryTimer);
    retryTimer = window.setTimeout(() => {
      if (my === session) void connect();
    }, RETRY_DELAY_MS);
  };

  const connect = async () => {
    teardown();
    const my = session;
    const settings = useSimStore.getState().ros;
    if (!/^wss?:\/\//i.test(settings.url)) {
      setRos({ status: 'error', error: 'URL must start with ws:// or wss://' });
      return;
    }
    setRos({ status: 'connecting', error: undefined });
    let lib: typeof RosLib;
    try {
      lib = await import('roslib');
    } catch {
      if (my === session) setRos({ status: 'error', error: 'Failed to load the ROS library.' });
      return;
    }
    if (my !== session) return;

    const r = new lib.Ros({});
    ros = r;
    r.on('connection', () => {
      if (my !== session) return;
      stateTopic = new lib.Topic<JointStateMsg>({
        ros: r,
        name: settings.stateTopic,
        messageType: 'sensor_msgs/msg/JointState',
        queue_size: 1,
      });
      stateTopic.advertise();
      commandTopic = new lib.Topic<JointCommandMsg>({
        ros: r,
        name: settings.commandTopic,
        messageType: 'sensor_msgs/msg/JointState',
        throttle_rate: 0,
        queue_length: 1,
      });
      commandTopic.subscribe(onCommand);
      publishTimer = window.setInterval(publish, PUBLISH_PERIOD_MS);
      setRos({ status: 'connected', error: undefined });
    });
    r.on('error', () => {
      scheduleRetry(my, `Cannot reach rosbridge at ${settings.url}.`);
    });
    r.on('close', () => {
      window.clearInterval(publishTimer);
      publishTimer = undefined;
      scheduleRetry(my, 'Connection closed.');
    });
    try {
      await r.connect(settings.url);
    } catch (err) {
      const msg = err instanceof Error ? err.message : String(err);
      scheduleRetry(my, `Connection failed (${msg}).`);
    }
  };

  const apply = (next: ConnKey) => {
    if (next.enabled) void connect();
    else {
      teardown();
      setRos({ status: 'off', error: undefined });
    }
  };

  const unsubscribe = useSimStore.subscribe((state) => {
    const next = keyOf(state.ros);
    if (sameKey(next, key)) return;
    key = next;
    apply(next);
  });

  if (key.enabled) apply(key);

  return () => {
    unsubscribe();
    teardown();
    if (useSimStore.getState().ros.status !== 'off') setRos({ status: 'off', error: undefined });
  };
}
