#!/usr/bin/env python3
import os
import sys
import json
import base64
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
import rclpy
from rclpy.parameter import Parameter
from std_msgs.msg import Float32
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration

JOINTS = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"]
angles = [0.0] * 6
speed_pct = 25
dirty = True
speed_dirty = True
lock = threading.Lock()

repo_root = os.path.dirname(os.path.abspath(__file__))
home_file = os.path.join(repo_root, "home_pose.json")

def load_home_pose():
    if os.path.exists(home_file):
        try:
            with open(home_file, "r") as f:
                data = json.load(f)
                if isinstance(data, list) and len(data) == 6:
                    return [float(x) for x in data]
        except Exception:
            pass
    return [0.0] * 6

saved_home = load_home_pose()

crest_path = os.path.join(repo_root, "etamu_crest.png")
crest_b64 = ""
if os.path.exists(crest_path):
    with open(crest_path, "rb") as f:
        crest_b64 = base64.b64encode(f.read()).decode("ascii")

crest_img_html = (
    f'<img src="data:image/png;base64,{crest_b64}" class="crest" alt="East Texas A&M Crest">'
    if crest_b64
    else ""
)

HTML = f"""<!DOCTYPE html>
<html>
<head>
<meta charset="utf-8">
<title>East Texas A&M — EB-65 Control Panel</title>
<style>
  body {{ font-family: system-ui, sans-serif; background: #0f141e; color: #eee; padding: 20px; max-width: 600px; margin: auto; }}
  .banner {{ background: #ffffff; border-bottom: 4px solid #f2a900; padding: 14px 18px; border-radius: 8px; margin-bottom: 16px; display: flex; align-items: center; justify-content: space-between; box-shadow: 0 4px 14px rgba(0,0,0,0.35); }}
  .crest {{ width: 76px; height: auto; flex-shrink: 0; }}
  .spacer {{ width: 76px; flex-shrink: 0; }}
  .title-block {{ flex: 1; text-align: center; display: flex; flex-direction: column; align-items: center; }}
  .uni-main {{ color: #00205b; font-size: 1.15rem; font-weight: 900; letter-spacing: 0.6px; line-height: 1.1; }}
  .uni-sub {{ display: flex; align-items: center; gap: 12px; margin: 5px 0 7px 0; color: #00205b; font-size: 0.76rem; font-weight: 800; letter-spacing: 5px; }}
  .uni-sub span:nth-child(2) {{ padding-left: 5px; }}
  .line {{ height: 2px; width: 28px; background: #f2a900; }}
  .arm-badge {{ background: #00205b; color: #f2a900; font-size: 0.72rem; font-weight: 800; padding: 3px 10px; border-radius: 4px; letter-spacing: 0.6px; }}
  .card {{ margin: 12px 0; background: #192130; padding: 12px 16px; border-radius: 8px; border: 1px solid #263248; }}
  .speed-card {{ border-color: #f2a90066; background: #162033; }}
  .top {{ display: flex; justify-content: space-between; margin-bottom: 6px; font-weight: 600; }}
  .tag {{ font-size: 0.72rem; padding: 2px 6px; border-radius: 4px; margin-left: 8px; background: #263238; color: #80cbc4; }}
  input[type=range] {{ width: 100%; accent-color: #f2a900; cursor: pointer; }}
  .btn-grid {{ display: grid; grid-template-columns: 1fr 1fr; gap: 10px; margin-top: 12px; }}
  button {{ background: #f2a900; color: #00205b; border: none; padding: 11px 14px; border-radius: 6px; font-weight: 800; cursor: pointer; font-size: 0.88rem; }}
  button:hover {{ filter: brightness(1.08); }}
  button.home {{ background: #00205b; color: #f2a900; border: 1px solid #f2a900; }}
  button.save {{ grid-column: span 2; background: #24334d; color: #e3f2fd; border: 1px solid #394e73; font-size: 0.84rem; }}
  #pad {{ margin-top: 12px; padding: 12px; background: #141c2b; border-radius: 6px; font-size: 0.82rem; color: #90caf9; line-height: 1.5; border: 1px solid #22304a; }}
</style>
</head>
<body>
  <div class="banner">
    {crest_img_html}
    <div class="title-block">
      <div class="uni-main">EAST TEXAS A&amp;M</div>
      <div class="uni-sub"><span class="line"></span><span>UNIVERSITY</span><span class="line"></span></div>
      <div class="arm-badge">EB-65 6-DOF ROBOTIC ARM — JOINT CONTROL</div>
    </div>
    <div class="spacer"></div>
  </div>

  <div class="card speed-card">
    <div class="top">
      <span>Motor Speed Limit <span class="tag" style="background:#00205b;color:#f2a900;">Live Scaling</span></span>
      <span id="spd_lbl" style="color:#f2a900;">25%</span>
    </div>
    <input id="spd_sl" type="range" min="10" max="100" step="5" value="25">
  </div>

  <div id="sliders"></div>

  <div class="btn-grid">
    <button onclick="zeroAll()">Move to Upright (0°)</button>
    <button class="home" onclick="goHome()">Go to Home</button>
    <button class="save" id="save_btn" onclick="saveHome()">Save Current Pose as Home</button>
  </div>

  <div id="pad">PS4 Controller: Press any button on your controller to connect...</div>

<script>
const joints = ["joint_1", "joint_2", "joint_3", "joint_4", "joint_5", "joint_6"];
const continuous = [true, false, false, true, false, true];
const limits = [
  [-Math.PI, Math.PI],
  [-1.2217, 2.6180],   // joint_2: -70° to 150°
  [-1.6406, 1.7453],   // joint_3: -94° to 100°
  [-Math.PI, Math.PI],
  [-3.1416, 0.0],      // joint_5: -180° to 0°
  [-Math.PI, Math.PI]
];
const vals = [0, 0, 0, 0, 0, 0];
let homePose = {json.dumps(saved_home)};
const container = document.getElementById("sliders");

document.getElementById("spd_sl").addEventListener("input", (e) => {{
  const spd = parseInt(e.target.value, 10);
  document.getElementById("spd_lbl").textContent = `${{spd}}%`;
  fetch("/speed", {{
    method: "POST",
    headers: {{"Content-Type": "application/json"}},
    body: JSON.stringify({{speed: spd}})
  }});
}});

joints.forEach((name, i) => {{
  const row = document.createElement("div");
  row.className = "card";
  const badge = continuous[i] ? '<span class="tag">360° Free</span>' : '<span class="tag">Bounded</span>';
  row.innerHTML = `
    <div class="top"><span>${{name}}${{badge}}</span><span id="lbl_${{i}}">0.00 rad (0.0°)</span></div>
    <input id="sl_${{i}}" type="range" min="${{limits[i][0]}}" max="${{limits[i][1]}}" step="0.01" value="0">
  `;
  container.appendChild(row);
  document.getElementById(`sl_${{i}}`).addEventListener("input", (e) => {{
    vals[i] = parseFloat(e.target.value);
    updateLabel(i);
    sendAngles();
  }});
}});

function wrapAngle(a) {{
  while (a > Math.PI) a -= 2 * Math.PI;
  while (a < -Math.PI) a += 2 * Math.PI;
  return a;
}}

function updateLabel(i) {{
  const deg = (vals[i] * 180 / Math.PI).toFixed(1);
  document.getElementById(`lbl_${{i}}`).textContent = `${{vals[i].toFixed(2)}} rad (${{deg}}°)`;
}}

function setPose(arr) {{
  for (let i = 0; i < 6; i++) {{
    vals[i] = Math.max(limits[i][0], Math.min(limits[i][1], arr[i]));
    document.getElementById(`sl_${{i}}`).value = vals[i];
    updateLabel(i);
  }}
  sendAngles();
}}

function zeroAll() {{
  setPose([0, 0, 0, 0, 0, 0]);
}}

function goHome() {{
  setPose(homePose);
}}

function saveHome() {{
  homePose = [...vals];
  fetch("/save_home", {{
    method: "POST",
    headers: {{"Content-Type": "application/json"}},
    body: JSON.stringify({{angles: homePose}})
  }}).then(() => {{
    const btn = document.getElementById("save_btn");
    btn.textContent = "Home Pose Saved!";
    setTimeout(() => {{ btn.textContent = "Save Current Pose as Home"; }}, 1800);
  }});
}}

let sending = false;
function sendAngles() {{
  if (sending) return;
  sending = true;
  fetch("/set", {{
    method: "POST",
    headers: {{"Content-Type": "application/json"}},
    body: JSON.stringify({{angles: vals}})
  }}).finally(() => {{ sending = false; }});
}}

function pollGamepad() {{
  const pads = navigator.getGamepads ? navigator.getGamepads() : [];
  const gp = Array.from(pads).find(p => p && p.connected);
  if (gp) {{
    const dead = (v, dz = 0.25) => (v !== undefined && Math.abs(v) > dz) ? v : 0;
    const spdScale = parseInt(document.getElementById("spd_sl").value, 10) / 100.0;
    const dt = 0.05 * spdScale;

    const l2 = gp.buttons[6]?.value > 0.08 ? gp.buttons[6].value : 0;
    const r2 = gp.buttons[7]?.value > 0.08 ? gp.buttons[7].value : 0;
    const triggerActive = (l2 > 0 || r2 > 0);
    const ly = triggerActive ? 0 : dead(gp.axes[1], 0.30);

    const deltas = [
      -dead(gp.axes[0], 0.25) * dt,
      -ly * dt,
      -dead(gp.axes[3], 0.25) * dt,
      -dead(gp.axes[2], 0.25) * dt,
      (r2 - l2) * dt,
      ((gp.buttons[5]?.pressed ? 1 : 0) - (gp.buttons[4]?.pressed ? 1 : 0)) * dt
    ];

    document.getElementById("pad").innerHTML =
      `<b>Connected:</b> ${{gp.id}}<br>` +
      `<b>Controls:</b> L-Stick (J1/J2) | R-Stick (J3/J4) | L2/R2 (J5) | L1/R1 (J6) | X (Upright) | Triangle (Home)`;

    let changed = false;
    for (let i = 0; i < 6; i++) {{
      if (deltas[i] !== 0) {{
        if (continuous[i]) {{
          vals[i] = wrapAngle(vals[i] + deltas[i]);
        }} else {{
          vals[i] = Math.max(limits[i][0], Math.min(limits[i][1], vals[i] + deltas[i]));
        }}
        document.getElementById(`sl_${{i}}`).value = vals[i];
        updateLabel(i);
        changed = true;
      }}
    }}
    if (gp.buttons[0]?.pressed) zeroAll();
    if (gp.buttons[3]?.pressed) goHome();
    if (changed) sendAngles();
  }}
  requestAnimationFrame(pollGamepad);
}}
requestAnimationFrame(pollGamepad);
</script>
</body>
</html>
"""

class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def do_GET(self):
        self.send_response(200)
        self.send_header("Content-Type", "text/html")
        self.end_headers()
        self.wfile.write(HTML.encode())

    def do_POST(self):
        global angles, speed_pct, dirty, speed_dirty, saved_home
        length = int(self.headers.get("Content-Length", 0))
        data = json.loads(self.rfile.read(length) or "{{}}")
        with lock:
            if self.path == "/set":
                angles = [float(x) for x in data["angles"]]
                dirty = True
            elif self.path == "/speed":
                speed_pct = max(10, min(100, int(data["speed"])))
                speed_dirty = True
            elif self.path == "/save_home":
                saved_home = [float(x) for x in data["angles"]]
                with open(home_file, "w") as f:
                    json.dump(saved_home, f)
        self.send_response(200)
        self.end_headers()

def main():
    global dirty, speed_dirty
    rclpy.init()
    use_sim = "--sim" in sys.argv
    node = rclpy.create_node(
        "web_joint_sliders",
        parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, use_sim)]
    )
    traj_pub = node.create_publisher(JointTrajectory, "/arm_controller/joint_trajectory", 10)
    speed_pub = node.create_publisher(Float32, "/stm32/speed_scale", 10)

    def ros_loop():
        global dirty, speed_dirty
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.005)
            with lock:
                should_send = dirty
                should_speed = speed_dirty
                target = list(angles)
                spd = speed_pct
                dirty = False
                speed_dirty = False
            if should_speed:
                s_msg = Float32()
                s_msg.data = spd / 100.0
                speed_pub.publish(s_msg)
            if should_send:
                msg = JointTrajectory()
                msg.joint_names = JOINTS
                pt = JointTrajectoryPoint()
                pt.positions = target
                dur_ns = int(80_000_000 * (100.0 / spd))
                pt.time_from_start = Duration(sec=dur_ns // 1_000_000_000, nanosec=dur_ns % 1_000_000_000)
                msg.points = [pt]
                traj_pub.publish(msg)
            time.sleep(0.03)

    threading.Thread(target=ros_loop, daemon=True).start()
    print("East Texas A&M EB-65 Control Panel running on port 8080!")
    HTTPServer.allow_reuse_address = True
    try:
        HTTPServer(("0.0.0.0", 8080), Handler).serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
