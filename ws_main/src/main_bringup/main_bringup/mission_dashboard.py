from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import threading
import time

from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import Log
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Bool

from leo_interfaces.action import DirectObject
from object_detection_interfaces.msg import ObjectsDetectedStamped

GOAL_STATUS_MAP = {
    0: "UNKNOWN",
    1: "ACCEPTED",
    2: "EXECUTING",
    3: "CANCELING",
    4: "SUCCEEDED",
    5: "CANCELED",
    6: "ABORTED",
}

HTML_PAGE = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>ROS 2 Mission &amp; Topic Monitor</title>
<style>
  :root {
    --bg: #f8fafc; --card: #ffffff; --border: #e2e8f0;
    --text: #0f172a; --muted: #64748b;
    --green: #16a34a; --red: #dc2626; --blue: #2563eb;
  }
  * { box-sizing: border-box; font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif; }
  body { margin: 0; padding: 20px; background: var(--bg); color: var(--text); }
  .container { max-width: 1120px; margin: 0 auto; }
  .header { display: flex; justify-content: space-between; align-items: center; margin-bottom: 18px; }
  .header h1 { margin: 0; font-size: 1.3rem; }
  .controls { display: grid; grid-template-columns: 1fr 1fr 2fr; gap: 14px; margin-bottom: 18px; }
  button {
    border: none; border-radius: 10px; padding: 15px; font-size: 1rem; font-weight: 700;
    cursor: pointer; transition: transform 0.06s;
  }
  button:active { transform: scale(0.98); }
  .btn-start { background: var(--green); color: #fff; }
  .btn-reset { background: #e2e8f0; color: var(--text); }
  .btn-estop { background: var(--red); color: #fff; font-size: 1.1rem; box-shadow: 0 4px 12px rgba(220,38,38,0.25); }
  .grid { display: grid; grid-template-columns: repeat(2, 1fr); gap: 16px; }
  .card { background: var(--card); border: 1px solid var(--border); border-radius: 12px; padding: 16px; }
  .card h2 { margin: 0 0 10px 0; font-size: 0.85rem; text-transform: uppercase; letter-spacing: 0.05em; color: var(--muted); }
  .row { display: flex; justify-content: space-between; padding: 7px 0; border-bottom: 1px solid #f1f5f9; font-size: 0.92rem; }
  .row:last-child { border-bottom: none; }
  .val { font-weight: 600; font-family: ui-monospace, SFMono-Regular, Menlo, monospace; }
  table { width: 100%; border-collapse: collapse; font-size: 0.88rem; }
  th, td { text-align: left; padding: 7px 8px; border-bottom: 1px solid #f1f5f9; }
  th { color: var(--muted); }
  .logs {
    background: #0f172a; color: #e2e8f0; border-radius: 8px; padding: 12px;
    font-family: ui-monospace, SFMono-Regular, Menlo, monospace; font-size: 0.82rem;
    height: 180px; overflow-y: auto; line-height: 1.45;
  }
  .dot { display: inline-block; width: 9px; height: 9px; border-radius: 50%; margin-right: 6px; }
</style>
</head>
<body>
<div class="container">
  <div class="header">
    <h1>ROS 2 Live Monitor &mdash; Leo Rover &amp; myCobot</h1>
    <span class="val" id="estopBanner" style="color:#16a34a;">STANDBY</span>
  </div>

  <div class="controls">
    <button class="btn-start" onclick="sendCmd('start')">&#9654; START</button>
    <button class="btn-reset" onclick="sendCmd('reset')">&#8635; PAUSE / RESET E-STOP</button>
    <button class="btn-estop" onclick="sendCmd('estop')">&#9888; EMERGENCY STOP (SPACE)</button>
  </div>

  <div class="grid">
    <div class="card">
      <h2>Action /direct_object Telemetry</h2>
      <div class="row"><span>Action Goal Status</span><span class="val" id="actStatus">IDLE</span></div>
      <div class="row"><span>Action Feedback</span><span class="val" id="actFeedback">-</span></div>
      <div class="row"><span>Total Goals Tracked</span><span class="val" id="goalCount">0</span></div>
    </div>

    <div class="card">
      <h2>Live Topic Variables</h2>
      <div class="row"><span>/detected_objects Age</span><span class="val" id="detAge">No data</span></div>
      <div class="row"><span>Detected Objects Count</span><span class="val" id="objCount">0</span></div>
      <div class="row"><span>/cmd_vel (lin_x, ang_z)</span><span class="val" id="cmdVel">0.00 m/s, 0.00 rad/s</span></div>
    </div>

    <div class="card" style="grid-column: span 2;">
      <h2>/detected_objects Stream</h2>
      <table>
        <thead><tr><th>#</th><th>Colour</th><th>Type</th><th>X (m)</th><th>Y (m)</th><th>Z (m)</th></tr></thead>
        <tbody id="objBody"><tr><td colspan="6" style="color:#94a3b8;">Waiting for /detected_objects...</td></tr></tbody>
      </table>
    </div>

    <div class="card" style="grid-column: span 2;">
      <h2>/rosout Sequence Logs</h2>
      <div class="logs" id="logBox">Waiting for ROS 2 logs...</div>
    </div>
  </div>
</div>

<script>
async function sendCmd(cmd) {
  await fetch('/api/command', {
    method: 'POST',
    headers: {'Content-Type': 'application/json'},
    body: JSON.stringify({command: cmd})
  });
  refresh();
}
document.addEventListener('keydown', (e) => {
  if (e.code === 'Space') { e.preventDefault(); sendCmd('estop'); }
});
async function refresh() {
  try {
    const res = await fetch('/api/state');
    const d = await res.json();

    const banner = document.getElementById('estopBanner');
    banner.textContent = d.estop_latched ? 'EMERGENCY STOP ACTIVE' : (d.enabled ? 'RUNNING' : 'STANDBY');
    banner.style.color = d.estop_latched ? '#dc2626' : (d.enabled ? '#2563eb' : '#16a34a');

    document.getElementById('actStatus').textContent = d.action_status;
    document.getElementById('actFeedback').textContent = d.action_feedback;
    document.getElementById('goalCount').textContent = d.goal_count;
    document.getElementById('detAge').textContent = d.det_age !== null ? d.det_age.toFixed(1) + ' s' : 'No data';
    document.getElementById('objCount').textContent = d.objects.length;
    document.getElementById('cmdVel').textContent = `${d.cmd_vel[0].toFixed(2)} m/s, ${d.cmd_vel[1].toFixed(2)} rad/s`;

    const tbody = document.getElementById('objBody');
    tbody.innerHTML = d.objects.length === 0
      ? '<tr><td colspan="6" style="color:#94a3b8;">No objects detected</td></tr>'
      : d.objects.map((o, i) => `<tr>
          <td>${i + 1}</td>
          <td><span class="dot" style="background:${o.colour}"></span>${o.colour}</td>
          <td>${o.type || '-'}</td>
          <td>${o.x.toFixed(3)}</td><td>${o.y.toFixed(3)}</td><td>${o.z.toFixed(3)}</td>
        </tr>`).join('');

    const logBox = document.getElementById('logBox');
    if (d.logs.length > 0) {
      logBox.innerHTML = d.logs.map(l => `<div>${l}</div>`).join('');
      logBox.scrollTop = logBox.scrollHeight;
    }
  } catch (e) {}
}
setInterval(refresh, 300);
refresh();
</script>
</body>
</html>
"""


class MissionDashboardNode(Node):

    def __init__(self) -> None:
        super().__init__("mission_dashboard")
        self.declare_parameter("port", 8080)
        self.port = self.get_parameter("port").get_parameter_value().integer_value

        self.enabled = False
        self.estop_latched = False
        self.action_status = "IDLE"
        self.action_feedback = "-"
        self.goal_count = 0
        self.objects = []
        self.last_det_ts = None
        self.cmd_vel = [0.0, 0.0]
        self.logs = deque(maxlen=50)

        # Control Publishers
        self.enable_pub = self.create_publisher(Bool, "/mission/enable", 10)
        self.estop_pub = self.create_publisher(Bool, "/mission/estop", 10)
        self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", 10)

        # Observer Subscribers
        self.create_subscription(ObjectsDetectedStamped, "/detected_objects", self.det_cb, 10)
        self.create_subscription(GoalStatusArray, "/direct_object/_action/status", self.status_cb, 10)
        self.create_subscription(
            DirectObject.Impl.FeedbackMessage, "/direct_object/_action/feedback", self.fb_cb, 10
        )
        self.create_subscription(Twist, "/cmd_vel", self.vel_cb, 10)
        self.create_subscription(Log, "/rosout", self.log_cb, 50)

        self._start_http()
        self.get_logger().info(f"Mission Dashboard Node running at http://localhost:{self.port}")

    def det_cb(self, msg: ObjectsDetectedStamped) -> None:
        self.last_det_ts = time.time()
        self.objects = [
            {
                "colour": o.colour,
                "type": o.type,
                "x": o.pose.position.x,
                "y": o.pose.position.y,
                "z": o.pose.position.z,
            }
            for o in msg.object_list.objects
        ]

    def status_cb(self, msg: GoalStatusArray) -> None:
        self.goal_count = len(msg.status_list)
        if msg.status_list:
            code = msg.status_list[-1].status
            self.action_status = GOAL_STATUS_MAP.get(code, f"CODE_{code}")

    def fb_cb(self, msg) -> None:
        self.action_feedback = str(msg.feedback.status)

    def vel_cb(self, msg: Twist) -> None:
        self.cmd_vel = [msg.linear.x, msg.angular.z]

    def log_cb(self, msg: Log) -> None:
        if msg.name != "mission_dashboard":
            self.logs.append(f"[{msg.name}] {msg.msg}")

    def handle_command(self, cmd: str) -> None:
        if cmd == "start":
            if self.estop_latched:
                return
            self.enabled = True
            self.enable_pub.publish(Bool(data=True))
        elif cmd == "reset":
            self.enabled = False
            self.estop_latched = False
            self.enable_pub.publish(Bool(data=False))
            self.estop_pub.publish(Bool(data=False))
        elif cmd == "estop":
            self.enabled = False
            self.estop_latched = True
            self.estop_pub.publish(Bool(data=True))
            self.enable_pub.publish(Bool(data=False))
            self.cmd_vel_pub.publish(Twist())

    def snapshot(self) -> dict:
        return {
            "enabled": self.enabled,
            "estop_latched": self.estop_latched,
            "action_status": self.action_status,
            "action_feedback": self.action_feedback,
            "goal_count": self.goal_count,
            "objects": self.objects,
            "det_age": (time.time() - self.last_det_ts) if self.last_det_ts else None,
            "cmd_vel": self.cmd_vel,
            "logs": list(self.logs),
        }

    def _start_http(self) -> None:
        node = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def do_GET(self):
                if self.path == "/":
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html; charset=utf-8")
                    self.end_headers()
                    self.wfile.write(HTML_PAGE.encode("utf-8"))
                elif self.path == "/api/state":
                    self.send_response(200)
                    self.send_header("Content-Type", "application/json")
                    self.end_headers()
                    self.wfile.write(json.dumps(node.snapshot()).encode("utf-8"))

            def do_POST(self):
                if self.path == "/api/command":
                    length = int(self.headers.get("Content-Length", 0))
                    body = json.loads(self.rfile.read(length).decode("utf-8"))
                    node.handle_command(body.get("command", ""))
                    self.send_response(200)
                    self.send_header("Content-Type", "application/json")
                    self.end_headers()
                    self.wfile.write(b'{"ok":true}')

        server = ThreadingHTTPServer(("0.0.0.0", self.port), Handler)
        threading.Thread(target=server.serve_forever, daemon=True).start()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MissionDashboardNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()