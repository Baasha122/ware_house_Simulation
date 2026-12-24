#!/usr/bin/env python3
"""
Smart Warehouse Digital Twin - Source <-> Destination Transit Bridge & Dashboard API
Runs on http://localhost:8770.

Clean transit mode (no target box / no pickup-place):
- Loops smoothly Source (HOME bay 0.0, -6.8) -> Destination (10.50, 0.00) -> Source.
- Keeps the EB300 6-DOF arm folded low & gripper closed while traveling.
- Uses true world pose (/model/agv_eb300/pose) with /odom fallback and /clock sync.
- Uses Pure-Pursuit line following with Schmitt-trigger turn/drive hysteresis.
"""
import argparse
import json
import math
import re
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PORT = 8770
WORLD = "smart_warehouse"
MODEL = "agv_eb300"
GRIP_CLOSED_M = 0.022

SOURCE_X = 0.0
SOURCE_Y = -6.8
SOURCE_YAW = math.pi / 2.0

DEST_X = 10.50
DEST_Y = 0.00

ARM_JOINTS = (
    "j1_base_yaw",
    "j2_shoulder_pitch",
    "j3_elbow_pitch",
    "j4_wrist1_roll",
    "j5_wrist2_pitch",
    "j6_wrist3_roll",
)

# Compact folded travel pose (well below Level-1 rack beams)
STOW_POSE_DEG = (112.411, -3.501, 89.146, 94.355)

STEPS_META = [
    "Rover ready at Source (HOME)",
    "Destination assigned (10.5, 0.0)",
    "Drive North to Main Highway",
    "Drive East to Destination",
    "Approaching Delivery Zone",
    "Arm stowed safely low",
    "Arrived at Destination",
    "Turn toward Source",
    "Drive West on Main Highway",
    "Drive South to HOME bay",
    "Back at Source (HOME)",
    "Repeat Source <-> Destination",
]


def log(msg: str):
    print(msg, flush=True)


def wrap_angle(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


def yaw_from_quat(qx, qy, qz, qw) -> float:
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def odom_to_world(ox: float, oy: float, oyaw: float):
    c, s = math.cos(SOURCE_YAW), math.sin(SOURCE_YAW)
    return (SOURCE_X + c * ox - s * oy, SOURCE_Y + s * ox + c * oy, wrap_angle(SOURCE_YAW + oyaw))


def _parse_block_fields(block_txt: str, keys):
    out = {}
    num_re = r"[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?"
    for k in keys:
        m = re.search(rf"\b{k}:\s*({num_re})", block_txt)
        if m:
            out[k] = float(m.group(1))
    return out


class GzTransportIO:
    """Native gz.transport13 with /clock + true world pose + /odom fallback."""

    def __init__(self, on_true_pose, on_odom, on_clock):
        self.on_true_pose = on_true_pose
        self.on_odom = on_odom
        self.on_clock = on_clock
        self.mode = "cli"
        self._node = None
        self._pubs = {}
        self._procs = []
        self._stop = False
        self._init_transport()

    def _init_transport(self):
        try:
            import gz.transport13 as gz_t
            from gz.msgs10.clock_pb2 import Clock
            from gz.msgs10.double_pb2 import Double
            from gz.msgs10.odometry_pb2 import Odometry
            from gz.msgs10.pose_pb2 import Pose
            from gz.msgs10.twist_pb2 import Twist

            self._msgs = (Double, Twist)
            self._node = gz_t.Node()
            self._pubs["/cmd_vel"] = self._node.advertise("/cmd_vel", Twist)
            for j in ARM_JOINTS + ("gripper_left_joint", "gripper_right_joint"):
                t = f"/model/{MODEL}/joint/{j}/0/cmd_pos"
                self._pubs[t] = self._node.advertise(t, Double)

            self._node.subscribe(Clock, "/clock", lambda m: self.on_clock(m.sim.sec + m.sim.nsec * 1e-9))
            self._node.subscribe(Pose, f"/model/{MODEL}/pose", lambda m: self.on_true_pose(
                m.position.x, m.position.y, yaw_from_quat(m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w)
            ))
            self._node.subscribe(Odometry, "/odom", lambda m: self.on_odom(
                m.pose.position.x, m.pose.position.y,
                yaw_from_quat(m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w)
            ))
            self.mode = "native"
            log("[GzIO] Native gz.transport13 active (/clock + PosePublisher + /odom).")
        except Exception as exc:
            self.mode = "cli"
            log(f"[GzIO] Native gz.transport13 unavailable ({exc!r}); using streaming CLI listeners.")
            threading.Thread(target=self._cli_stream_clock, daemon=True).start()
            threading.Thread(target=self._cli_stream_pose, daemon=True).start()
            threading.Thread(target=self._cli_stream_odom, daemon=True).start()

    def _cli_stream_clock(self):
        while not self._stop:
            try:
                p = subprocess.Popen(
                    ["gz", "topic", "-e", "-t", "/clock"],
                    stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1,
                )
                self._procs.append(p)
                sec = nsec = 0
                for line in p.stdout:
                    if self._stop:
                        break
                    ms = re.search(r"sec:\s*(\d+)", line)
                    mn = re.search(r"nsec:\s*(\d+)", line)
                    if "sim {" in line:
                        sec = nsec = 0
                    elif ms and "nsec" not in line:
                        sec = int(ms.group(1))
                    elif mn:
                        nsec = int(mn.group(1))
                        self.on_clock(sec + nsec * 1e-9)
                p.terminate()
            except Exception:
                time.sleep(0.5)

    def _cli_stream_pose(self):
        while not self._stop:
            try:
                p = subprocess.Popen(
                    ["gz", "topic", "-e", "-t", f"/model/{MODEL}/pose"],
                    stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1,
                )
                self._procs.append(p)
                buf = []
                for line in p.stdout:
                    if self._stop:
                        break
                    if "position {" in line:
                        buf = [line]
                        continue
                    buf.append(line)
                    if line.strip() == "}" and len(buf) > 4:
                        txt = "".join(buf)
                        if "orientation" in txt:
                            pm_b = re.search(r"position\s*\{([^}]*)\}", txt)
                            qm_b = re.search(r"orientation\s*\{([^}]*)\}", txt)
                            if pm_b and qm_b:
                                pf = _parse_block_fields(pm_b.group(1), ("x", "y"))
                                qf = _parse_block_fields(qm_b.group(1), ("x", "y", "z", "w"))
                                px, py = pf.get("x", 0.0), pf.get("y", 0.0)
                                qx, qy, qz, qw = qf.get("x", 0.0), qf.get("y", 0.0), qf.get("z", 0.0), qf.get("w", 1.0)
                                self.on_true_pose(px, py, yaw_from_quat(qx, qy, qz, qw))
                                buf.clear()
                p.terminate()
            except Exception:
                time.sleep(0.5)

    def _cli_stream_odom(self):
        while not self._stop:
            try:
                p = subprocess.Popen(
                    ["gz", "topic", "-e", "-t", "/odom"],
                    stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1,
                )
                self._procs.append(p)
                buf = []
                for line in p.stdout:
                    if self._stop:
                        break
                    if "pose {" in line:
                        buf = [line]
                        continue
                    buf.append(line)
                    if "twist {" in line and buf:
                        txt = "".join(buf)
                        buf.clear()
                        pm_b = re.search(r"position\s*\{([^}]*)\}", txt)
                        qm_b = re.search(r"orientation\s*\{([^}]*)\}", txt)
                        if pm_b and qm_b:
                            pf = _parse_block_fields(pm_b.group(1), ("x", "y"))
                            qf = _parse_block_fields(qm_b.group(1), ("x", "y", "z", "w"))
                            ox, oy = pf.get("x", 0.0), pf.get("y", 0.0)
                            qx, qy, qz, qw = qf.get("x", 0.0), qf.get("y", 0.0), qf.get("z", 0.0), qf.get("w", 1.0)
                            self.on_odom(ox, oy, yaw_from_quat(qx, qy, qz, qw))
                p.terminate()
            except Exception:
                time.sleep(0.5)

    def pub_twist(self, vx: float, wz: float):
        if self.mode == "native":
            m = self._msgs[1]()
            m.linear.x = float(vx)
            m.angular.z = float(wz)
            self._pubs["/cmd_vel"].publish(m)
        else:
            subprocess.run(
                ["gz", "topic", "-t", "/cmd_vel", "-m", "gz.msgs.Twist",
                 "-p", f"linear: {{x: {vx:.3f}}}, angular: {{z: {wz:.3f}}}"],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False, timeout=1.5,
            )

    def pub_double(self, topic: str, val: float):
        if self.mode == "native":
            m = self._msgs[0]()
            m.data = float(val)
            self._pubs[topic].publish(m)
        else:
            subprocess.run(
                ["gz", "topic", "-t", topic, "-m", "gz.msgs.Double", "-p", f"data: {val:.6f}"],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=False, timeout=1.5,
            )

    def close(self):
        self._stop = True
        for p in self._procs:
            try:
                p.terminate()
            except Exception:
                pass


class WarehouseController:
    def __init__(self):
        self.lock = threading.Lock()
        self.running = False
        self.estop = False
        self.stop_req = False
        self.step = 1
        self.status_text = "Idle at Source (HOME 0.0, -6.8) - waiting for Gazebo /clock"
        self.box_status = "NO PAYLOAD"
        self.delivery_status = "READY"
        self.battery_pct = 96.4
        self.deliveries_completed = 0
        self.sim_time = 0.0
        self.clock_ok = False
        self.pose_ok = False
        self.has_true_pose = False
        self.agv_pose = {"x": SOURCE_X, "y": SOURCE_Y, "yaw": SOURCE_YAW}
        self.path_points = [[SOURCE_X, SOURCE_Y]]
        self.io = GzTransportIO(self._on_true_pose, self._on_odom, self._on_clock)
        threading.Thread(target=self._startup_stow, daemon=True).start()

    def _startup_stow(self):
        self._wait_sim(1.0)
        self._send_arm_stow()

    def _on_clock(self, t: float):
        with self.lock:
            self.sim_time = t
            self.clock_ok = True

    def _on_true_pose(self, x: float, y: float, yaw: float):
        with self.lock:
            self.has_true_pose = True
            self.pose_ok = True
            self.agv_pose = {"x": x, "y": y, "yaw": yaw}
            if self.running:
                last = self.path_points[-1]
                if math.hypot(x - last[0], y - last[1]) > 0.12:
                    self.path_points.append([round(x, 2), round(y, 2)])
                    if len(self.path_points) > 400:
                        self.path_points.pop(0)

    def _on_odom(self, ox: float, oy: float, oyaw: float):
        with self.lock:
            if self.has_true_pose:
                return
            wx, wy, wyaw = odom_to_world(ox, oy, oyaw)
            self.pose_ok = True
            self.agv_pose = {"x": wx, "y": wy, "yaw": wyaw}

    def _wait_sim(self, sim_seconds: float) -> bool:
        t_wall_end = time.time() + max(10.0, sim_seconds * 6.0)
        with self.lock:
            start_sim = self.sim_time
            have_clk = self.clock_ok
        if not have_clk:
            t0 = time.time()
            while time.time() - t0 < sim_seconds:
                if self.estop or self.stop_req:
                    return False
                time.sleep(0.05)
            return True
        while time.time() < t_wall_end:
            if self.estop or self.stop_req:
                return False
            with self.lock:
                elapsed = self.sim_time - start_sim
            if elapsed >= sim_seconds:
                return True
            time.sleep(0.04)
        return True

    def _send_arm_stow(self):
        j1, j2, j3, j5 = STOW_POSE_DEG
        for jname, deg in zip(ARM_JOINTS, (j1, j2, j3, 0.0, j5, 0.0)):
            self.io.pub_double(f"/model/{MODEL}/joint/{jname}/0/cmd_pos", math.radians(deg))
        self.io.pub_double(f"/model/{MODEL}/joint/gripper_left_joint/0/cmd_pos", GRIP_CLOSED_M)
        self.io.pub_double(f"/model/{MODEL}/joint/gripper_right_joint/0/cmd_pos", GRIP_CLOSED_M)

    def _set_state(self, step, text, deliv=None):
        with self.lock:
            self.step = step
            self.status_text = text
            if deliv is not None:
                self.delivery_status = deliv
            x, y, yaw = self.agv_pose["x"], self.agv_pose["y"], math.degrees(self.agv_pose["yaw"])
        log(f"[STEP {step:02d}/12] {text} | pose=({x:.2f}, {y:.2f}, {yaw:.0f} deg)")

    def _goto(self, tx: float, ty: float, final_yaw: float, pos_tol: float = 0.12, max_speed: float = 0.45) -> bool:
        """Pure-Pursuit line follower with Schmitt-trigger turn/drive hysteresis."""
        with self.lock:
            sx, sy = self.agv_pose["x"], self.agv_pose["y"]
        seg_dx, seg_dy = tx - sx, ty - sy
        seg_len = math.hypot(seg_dx, seg_dy)
        ux, uy = (seg_dx / seg_len, seg_dy / seg_len) if seg_len > 1e-3 else (1.0, 0.0)
        lookahead = 0.70
        turning = True
        deadline = time.time() + 140.0
        dt = 0.08 if self.io.mode == "native" else 0.14
        last_log = 0.0
        while time.time() < deadline:
            if self.estop or self.stop_req:
                self.io.pub_twist(0.0, 0.0)
                return False
            with self.lock:
                x, y, yaw = self.agv_pose["x"], self.agv_pose["y"], self.agv_pose["yaw"]
                self.battery_pct = max(12.0, self.battery_pct - 0.002)
            dx, dy = tx - x, ty - y
            dist = math.hypot(dx, dy)
            if dist > pos_tol:
                if seg_len > 0.15:
                    proj = max(0.0, min(seg_len, (x - sx) * ux + (y - sy) * uy))
                    target_s = min(seg_len, proj + lookahead)
                    gx, gy = sx + ux * target_s, sy + uy * target_s
                else:
                    gx, gy = tx, ty
                target_h = math.atan2(gy - y, gx - x)
                herr = wrap_angle(target_h - yaw)
                if turning and abs(herr) < 0.18:
                    turning = False
                elif not turning and abs(herr) > 0.96:
                    turning = True
                if turning:
                    vx = 0.0
                    wz = max(-0.45, min(0.45, 1.15 * herr))
                else:
                    vx = max(0.14, min(max_speed, 0.70 * dist))
                    wz = max(-0.35, min(0.35, 1.05 * herr))
                if time.time() - last_log > 0.9:
                    mode = "TURN" if turning else "DRIVE"
                    log(f"[LINE:{mode}] pos=({x:.2f},{y:.2f},{math.degrees(yaw):.0f}deg) herr={math.degrees(herr):.0f}deg cmd=({vx:.2f},{wz:.2f}) d={dist:.2f}m")
                    last_log = time.time()
                self.io.pub_twist(vx, wz)
                self._wait_sim(dt)
                continue
            yerr = wrap_angle(final_yaw - yaw)
            if abs(yerr) > 0.12:
                wz = max(-0.40, min(0.40, 1.0 * yerr))
                self.io.pub_twist(0.0, wz)
                self._wait_sim(dt)
                continue
            self.io.pub_twist(0.0, 0.0)
            self._wait_sim(0.5)
            return True
        self.io.pub_twist(0.0, 0.0)
        return False

    def snapshot(self):
        with self.lock:
            return {
                "running": self.running,
                "estop": self.estop,
                "pose_ok": self.pose_ok,
                "true_pose": self.has_true_pose,
                "sim_time": round(self.sim_time, 1),
                "io_mode": self.io.mode,
                "step": self.step,
                "step_label": STEPS_META[max(0, min(11, self.step - 1))],
                "status_text": self.status_text,
                "box_status": self.box_status,
                "delivery_status": self.delivery_status,
                "battery_pct": round(self.battery_pct, 1),
                "deliveries_completed": self.deliveries_completed,
                "agv": dict(self.agv_pose),
                "path": list(self.path_points),
                "steps": STEPS_META,
            }

    def start(self):
        with self.lock:
            if self.running:
                return
            self.estop = False
            self.stop_req = False
            self.running = True
            self.path_points = [[round(self.agv_pose["x"], 2), round(self.agv_pose["y"], 2)]]
        threading.Thread(target=self._run, daemon=True).start()

    def stop(self):
        self.stop_req = True
        self.io.pub_twist(0.0, 0.0)
        with self.lock:
            self.running = False
            self.status_text = "Stopped by operator"

    def trigger_estop(self):
        self.estop = True
        self.stop_req = True
        self.io.pub_twist(0.0, 0.0)
        with self.lock:
            self.running = False
            self.status_text = "EMERGENCY STOP ENGAGED"

    def _run(self):
        try:
            t0 = time.time()
            while not self.pose_ok and time.time() - t0 < 8.0:
                time.sleep(0.1)
            if not self.pose_ok:
                self._set_state(1, "ERROR: No pose from Gazebo - check world is running (unpaused).")
                return

            trip = 0
            while not self.estop and not self.stop_req:
                trip += 1
                with self.lock:
                    self.path_points = [[round(self.agv_pose["x"], 2), round(self.agv_pose["y"], 2)]]

                self._set_state(1, f"Trip #{trip}: arm stowed at Source (0.0, -6.8)", "READY")
                self._send_arm_stow()
                if not self._wait_sim(1.0):
                    return

                self._set_state(2, f"Trip #{trip}: going from Source to Destination ({DEST_X:.1f}, {DEST_Y:.1f})", "TO DEST")
                self._set_state(3, "Driving North from Source to Main Highway (0.0, 0.0)")
                if not self._goto(0.0, 0.0, 0.0, pos_tol=0.14, max_speed=0.45):
                    return

                self._set_state(4, f"Driving East down Main Highway to Destination ({DEST_X:.1f}, {DEST_Y:.1f})")
                if not self._goto(DEST_X, DEST_Y, math.pi, pos_tol=0.14, max_speed=0.45):
                    return

                with self.lock:
                    self.deliveries_completed += 1
                    total = self.deliveries_completed
                self._set_state(7, f"Arrived at Destination! Trip #{total} complete.", "AT DEST")
                if not self._wait_sim(1.5):
                    return

                self._set_state(9, "Driving West back along Main Highway to (0.0, 0.0)", "RETURNING")
                if not self._goto(0.0, 0.0, -math.pi / 2.0, pos_tol=0.14, max_speed=0.45):
                    return

                self._set_state(10, "Driving South back to Source (HOME 0.0, -6.8)")
                if not self._goto(SOURCE_X, SOURCE_Y, SOURCE_YAW, pos_tol=0.10, max_speed=0.42):
                    return

                self._set_state(12, f"Trip #{trip} done - back at Source! Repeating in 1.5s...", "AT SOURCE")
                if not self._wait_sim(1.5):
                    return
        finally:
            self.io.pub_twist(0.0, 0.0)
            with self.lock:
                self.running = False


CTRL = None


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        return

    def _send(self, code, obj):
        body = json.dumps(obj).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path.startswith("/api/state"):
            return self._send(200, CTRL.snapshot())
        return self._send(404, {"error": "not found"})

    def do_POST(self):
        if self.path.startswith("/api/start"):
            CTRL.start()
            return self._send(200, {"ok": True, "state": CTRL.snapshot()})
        if self.path.startswith("/api/stop"):
            CTRL.stop()
            return self._send(200, {"ok": True, "state": CTRL.snapshot()})
        if self.path.startswith("/api/estop"):
            CTRL.trigger_estop()
            return self._send(200, {"ok": True, "state": CTRL.snapshot()})
        if self.path.startswith("/api/reset"):
            CTRL.stop()
            with CTRL.lock:
                CTRL.estop = False
                CTRL.step = 1
                CTRL.battery_pct = 96.4
                CTRL.status_text = "Reset - live pose synced from Gazebo"
                CTRL.box_status = "NO PAYLOAD"
                CTRL.delivery_status = "READY"
            return self._send(200, {"ok": True, "state": CTRL.snapshot()})
        return self._send(404, {"error": "not found"})


def main():
    global CTRL
    ap = argparse.ArgumentParser()
    ap.add_argument("--test", choices=["stow"], help="Print stow configuration")
    args = ap.parse_args()
    if args.test == "stow":
        log(f"Source=({SOURCE_X},{SOURCE_Y}) Dest=({DEST_X},{DEST_Y}) StowDeg={STOW_POSE_DEG}")
        return
    CTRL = WarehouseController()
    log(f"Smart Warehouse Transit Bridge listening on http://localhost:{PORT} ...")
    try:
        ThreadingHTTPServer(("0.0.0.0", PORT), Handler).serve_forever()
    finally:
        CTRL.io.close()


if __name__ == "__main__":
    main()
