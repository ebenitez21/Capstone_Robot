"""Pi bridge for the STM32 ARM6 V1 commissioning interface. See README.md."""
import argparse
import json
import math
from pathlib import Path
import time

NAMES = ("base_yaw", "shoulder_pitch", "elbow_pitch", "forearm_roll", "wrist_bend", "tool_roll")
PERIOD = 0.05


def calibration(path, references, only=None):
    data = json.loads(Path(path).read_text())
    profiles = data["axes"]
    if set(profiles) != set(NAMES) or len(references) != (1 if only else len(NAMES)):
        raise ValueError("Supply a current position in radians for each selected joint")
    data["selected"] = (only,) if only else NAMES
    if only:
        references = [references[0] if name == only else 0. for name in NAMES]
    for name, ref in zip(NAMES, references):
        if name not in data["selected"]:
            continue
        p = profiles[name]
        for key in ("pulses_per_rad", "min_rad", "max_rad", "max_rad_s", "max_rad_s2"):
            if type(p.get(key)) not in (int, float) or not math.isfinite(p[key]):
                raise ValueError(f"Measure {name}.{key} before enabling motion")
        if not (p["pulses_per_rad"] > 0 and 0 < p["max_rad_s"] and 0 < p["max_rad_s2"]
                and math.isfinite(ref) and p["min_rad"] <= ref <= p["max_rad"]):
            raise ValueError(f"Invalid scale, limits or reference for {name}")
        if type(p.get("joy_axis")) is not int or p["joy_axis"] < 0:
            raise ValueError(f"Set the joystick axis index for {name}")
        if p.get("dir_sign") not in (-1, 1) or p.get("joy_sign") not in (-1, 1):
            raise ValueError(f"Verify direction and joystick signs for {name}")
        if name == "shoulder_pitch" and p.get("mate_sign") not in (-1, 1):
            raise ValueError("Verify the second shoulder direction independently")
    if len({profiles[n]["joy_axis"] for n in data["selected"]}) != len(data["selected"]):
        raise ValueError("Assign each joint a distinct joystick axis")
    if type(data.get("deadman_button")) is not int or data["deadman_button"] < 0:
        raise ValueError("Set the actual hold-to-run button index")
    return data, references


class Planner:
    def __init__(self, config, ref):
        self.axes = [config["axes"][name] for name in NAMES]
        self.selected = [name in config["selected"] for name in NAMES]
        self.pos = list(ref)
        self.vel = [0.] * 6
        self.steps = [round(q*p["pulses_per_rad"]) if used else 0
                      for q, p, used in zip(ref, self.axes, self.selected)]
        self.path = []
        self.path_tick = 0

    def setup_commands(self):
        for i, p in enumerate(self.axes):
            if not self.selected[i]:
                continue
            scale = p["pulses_per_rad"]
            lo, hi = math.ceil(p["min_rad"]*scale), math.floor(p["max_rad"]*scale)
            rate = math.ceil(p["max_rad_s"]*scale/20)*20
            if not (-10000000 <= lo <= self.steps[i] <= hi <= 10000000 and lo < hi and 20 <= rate <= 200):
                raise ValueError(f"{NAMES[i]} exceeds commissioning limits or has an empty range")
            mate = p["mate_sign"] if i == 1 else 0
            yield f"CFG {i+1} {lo} {self.steps[i]} {hi} {rate} {p['dir_sign']} {mate}"

    def frame(self, positions):
        steps, velocities = [], []
        for i, (q, p) in enumerate(zip(positions, self.axes)):
            if not self.selected[i]:
                if q != self.pos[i]:
                    raise ValueError("Unconfigured joint requested")
                steps.append(0)
                velocities.append(0.)
                continue
            v = (q - self.pos[i])/PERIOD
            if (not math.isfinite(q) or not p["min_rad"] <= q <= p["max_rad"] or
                    abs(v) > p["max_rad_s"] + 1e-8 or
                    abs(v-self.vel[i]) > p["max_rad_s2"]*PERIOD + 1e-8):
                raise ValueError(f"{NAMES[i]} position, velocity or acceleration limit")
            steps.append(round(q*p["pulses_per_rad"]))
            velocities.append(v)
        delta = [b-a for a,b in zip(self.steps, steps)]
        self.steps, self.pos, self.vel = steps, list(positions), velocities
        return delta

    def jog(self, sticks):
        pos = []
        for q, v, p, used in zip(self.pos, self.vel, self.axes, self.selected):
            if not used:
                pos.append(q)
                continue
            x = sticks[p["joy_axis"]]
            if not math.isfinite(x) or abs(x) > 1.001:
                raise ValueError("Invalid joystick sample")
            target = 0 if abs(x) < 0.1 else x*p["joy_sign"]*p["max_rad_s"]
            dv = p["max_rad_s2"]*PERIOD
            new_v = v + max(-dv, min(dv, target-v))
            pos.append(q+new_v*PERIOD)
        return self.frame(pos)

    def trajectory(self, msg):
        if self.path or any(abs(v) > 1e-8 for v in self.vel):
            raise ValueError("Wait for the previous trajectory to settle")
        if len(msg.joint_names) != 6 or set(msg.joint_names) != set(NAMES):
            raise ValueError("Expected all six joint names exactly once")
        if msg.header.stamp.sec or msg.header.stamp.nanosec or msg.header.frame_id:
            raise ValueError("Supply an immediate trajectory with an empty header")
        if not 1 <= len(msg.points) <= 600:
            raise ValueError("Trajectory must contain 1..600 points")
        order = [msg.joint_names.index(n) for n in NAMES]
        path, start, last = [], list(self.pos), 0
        for point in msg.points:
            if len(point.positions) != 6 or point.velocities or point.accelerations or point.effort:
                raise ValueError("Supply position-only trajectory points")
            ns = point.time_from_start.sec*1000000000 + point.time_from_start.nanosec
            if ns <= 0 or ns % 50000000 or ns > 30000000000:
                raise ValueError("Use increasing 50 ms time points within 30 s")
            end = ns // 50000000
            if end <= last:
                raise ValueError("Trajectory times must increase")
            target = [point.positions[i] for i in order]
            for k in range(1, end-last+1):
                path.append([a+(b-a)*k/(end-last) for a,b in zip(start,target)])
            last, start = end, target
        path.append(list(start))  # validate deceleration to rest as well
        # Preflight the entire move before accepting its first segment.
        saved = self.steps, self.pos, self.vel
        try:
            for q in path:
                self.frame(q)
        finally:
            self.steps, self.pos, self.vel = saved
        self.path, self.path_tick = path, 0

    def next_point(self):
        if not self.path:
            return self.frame(self.pos)
        d = self.frame(self.path[self.path_tick])
        self.path_tick += 1
        if self.path_tick == len(self.path):
            self.path = []
        return d


def exchange(port, line):
    port.write((line+"\n").encode("ascii"))
    response = port.read_until(b"\n", 160)
    if not response.endswith(b"\n"):
        raise RuntimeError(f"No complete reply to {line.split()[0]}")
    return response.decode("ascii").strip()


def expect(port, line, expected):
    response = exchange(port, line)
    if response != expected:
        raise RuntimeError(f"{line.split()[0]} returned {response!r}")


def run(args):
    import serial
    with serial.Serial(args.port,115200,timeout=.075,write_timeout=.05,exclusive=True) as port:
        port.reset_input_buffer()
        status = exchange(port, "STATUS")
        if status == "BENCH7 TOPDOWN IDLE":
            expect(port, "VERSION", "ARM6 V1 TOPDOWN")
        elif not status.startswith("ARM6 V1 DISARMED "):
            raise RuntimeError(f"Unexpected board state: {status}")
        print(status, flush=True)
        if args.probe:
            return
        if not args.config or args.ref is None or not args.mode:
            raise ValueError("Live sessions require --mode, --config and fresh --ref values")
        if args.only and args.mode != "jog":
            raise ValueError("--only applies to single-joint jog commissioning")
        config, references = calibration(args.config, args.ref, args.only)
        planner = Planner(config,references)
        commands = list(planner.setup_commands())
        if status == "BENCH7 TOPDOWN IDLE":
            expect(port,"CONTROL","ARM6 V1 DISARMED")
        expect(port,"STOP","STOPPED")
        live(port, config, planner, commands, args.mode)


def live(port, config, planner, commands, mode):
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Joy
    from trajectory_msgs.msg import JointTrajectory
    rclpy.init(args=[])
    node = rclpy.create_node("eb65_arm_bridge")
    joy, released, armed = None, False, False
    used_axes = [p for p, used in zip(planner.axes, planner.selected) if used]
    received = 0.
    sequence = 1

    def joystick(msg):
        nonlocal joy, received, released
        age = node.get_clock().now().nanoseconds - (msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec)
        if not 0 <= age <= 150000000:
            raise ValueError("Stale joystick timestamp")
        if (len(msg.buttons) <= config["deadman_button"] or
                len(msg.axes) <= max(p["joy_axis"] for p in used_axes)):
            raise ValueError("Joystick layout differs from profile")
        down = msg.buttons[config["deadman_button"]] == 1
        if not down:
            released = True
            if armed:
                raise RuntimeError("Hold-to-run released")
        joy, received = msg, time.monotonic()

    def trajectory(msg):
        if armed:
            planner.trajectory(msg)

    qos = QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
    node.create_subscription(Joy, "/joy", joystick, qos)
    if mode == "trajectory":
        node.create_subscription(JointTrajectory, "/arm/trajectory", trajectory, 1)
    try:
        for cfg in commands:
            expect(port,cfg,"OK CFG")
        print("Release hold-to-run, center sticks, then hold to enable.",flush=True)
        deadline = time.monotonic()
        while rclpy.ok():
            rclpy.spin_once(node,timeout_sec=max(0., min(.01,deadline-time.monotonic())))
            now = time.monotonic()
            if armed and now-received > .15:
                raise RuntimeError("Joystick updates expired")
            if now < deadline:
                continue
            if armed and now-deadline > .025:
                raise RuntimeError("Pi missed its frame deadline")
            deadline = deadline+PERIOD if armed else now+PERIOD
            if not armed:
                if (joy is None or not released or now-received > .15
                        or joy.buttons[config["deadman_button"]] != 1
                        or any(not math.isfinite(joy.axes[p["joy_axis"]]) or
                               abs(joy.axes[p["joy_axis"]]) >= .1 for p in used_axes)):
                    continue
                expect(port,"ARM","OK ARM")
                armed = True
            d = planner.jog(joy.axes) if mode == "jog" else planner.next_point()
            expect(port,"SEG "+str(sequence)+" "+" ".join(map(str,d)),"OK SEG")
            sequence += 1
    finally:
        try:
            port.write(b"STOP\n")
        finally:
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    parser.add_argument("--probe", action="store_true")
    parser.add_argument("--mode", choices=("jog","trajectory"))
    parser.add_argument("--config")
    parser.add_argument("--only", choices=NAMES)
    parser.add_argument("--ref", type=float, nargs="+", metavar="RAD")
    run(parser.parse_args())
