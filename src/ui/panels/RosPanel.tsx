import { useSimStore } from '@state';
import { copyText } from '../actions';
import { Icon } from '../components/Icon';
import { Badge, IconButton, TextField, Toggle } from '../components/controls';
import { Group, Panel } from '../components/Panel';

const LAUNCH_CMD = 'ros2 launch rosbridge_server rosbridge_websocket_launch.xml';

const STATUS_TONE = {
  off: 'neutral',
  connecting: 'warn',
  connected: 'ok',
  error: 'danger',
} as const;

function RosStatusBadge() {
  const status = useSimStore((s) => s.ros.status);
  if (status === 'off') return null;
  return <Badge tone={STATUS_TONE[status]}>{status}</Badge>;
}

export function RosPanel() {
  const ros = useSimStore((s) => s.ros);
  const setRos = useSimStore((s) => s.setRos);
  return (
    <Panel
      id="ros"
      title="ROS 2 bridge"
      icon="network"
      defaultOpen={false}
      badge={<RosStatusBadge />}
    >
      <Toggle
        label="Enable bridge"
        hint="Connects to rosbridge over WebSocket"
        checked={ros.enabled}
        onChange={(enabled) => setRos({ enabled })}
      />
      <Group title="Connection">
        <div className="form-grid">
          <label className="field-label">URL</label>
          <TextField
            monospace
            label="rosbridge WebSocket URL"
            value={ros.url}
            placeholder="ws://localhost:9090"
            onCommit={(url) => setRos({ url: url.trim() })}
          />
          <label className="field-label" data-tip="sensor_msgs/JointState published at ~30 Hz">
            Publish
          </label>
          <TextField
            monospace
            label="Joint state topic"
            value={ros.stateTopic}
            onCommit={(t) => setRos({ stateTopic: t.trim() || '/joint_states' })}
          />
          <label
            className="field-label"
            data-tip="sensor_msgs/JointState positions applied to the robot"
          >
            Command
          </label>
          <TextField
            monospace
            label="Joint command topic"
            value={ros.commandTopic}
            onCommit={(t) => setRos({ commandTopic: t.trim() || '/joint_command' })}
          />
        </div>
        <div className={`ros-status ros-${ros.status}`} role="status">
          <span className="status-dot" aria-hidden="true" />
          <span>
            {ros.status === 'off' && 'Disconnected'}
            {ros.status === 'connecting' && `Connecting to ${ros.url}…`}
            {ros.status === 'connected' && `Connected to ${ros.url}`}
            {ros.status === 'error' && 'Connection error'}
          </span>
        </div>
        {ros.error && (
          <div className="callout callout-danger">
            <Icon name="alert" size={14} />
            <span>{ros.error}</span>
          </div>
        )}
      </Group>
      <Group title="Setup">
        <p className="muted small">Start rosbridge on the ROS 2 machine, then enable the bridge:</p>
        <div className="code-row">
          <code>{LAUNCH_CMD}</code>
          <IconButton
            icon="copy"
            size="sm"
            variant="ghost"
            label="Copy launch command"
            onClick={() => void copyText(LAUNCH_CMD, 'Command')}
          />
        </div>
        <p className="muted small">
          Commands are matched by joint name (or by order when names are empty) and ignored while a
          program plays or the gizmo is dragged.
        </p>
      </Group>
    </Panel>
  );
}
