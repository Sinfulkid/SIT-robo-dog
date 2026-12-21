import json, math, os, time
from typing import Any, Dict, List, Optional
from geometry_msgs.msg import Twist
from unitree_go.msg import SportModeState
import rclpy
from rclpy.node import Node
from unitree_api.msg import Request

SPORT_API_ID_MOVE = 1008
DEFAULT_ROUTE_PATH = os.path.expanduser("~/.ros/go2_tr_route.json")

class Go2TeachRepeat(Node):
    def __init__(self) -> None:
        super().__init__("go2_teach_repeat")
        self.declare_parameter("mode", "idle")
        self.declare_parameter("route_file", DEFAULT_ROUTE_PATH)
        self.declare_parameter("cmd_rate_hz", 20.0)
        self.declare_parameter("min_segment_sec", 0.2)
        self.mode = str(self.get_parameter("mode").value)
        self.route_file = str(self.get_parameter("route_file").value)
        rate_hz = float(self.get_parameter("cmd_rate_hz").value)
        self.min_segment_sec = float(self.get_parameter("min_segment_sec").value)
        self.msg_id = 1
        self.pub = self.create_publisher(Request, "/api/sport/request", 10)
        self.create_subscription(Twist, "/cmd_vel_teach", self._on_teach_cmd, 10)
        self.create_subscription(SportModeState, "/sportmodestate", self._on_sport_state, 10)
        self.last_state_time = None
        self.recorded: List[Dict[str, Any]] = []
        self.active_seg: Optional[Dict[str, Any]] = None
        self.last_teach_time: Optional[float] = None
        self.replay_route: List[Dict[str, Any]] = []
        self.replay_idx = 0
        self.replay_start = time.monotonic()
        if self.mode == "repeat":
            self._load_route()
        self.timer = self.create_timer(1.0 / rate_hz, self._tick)
        self.get_logger().info(f"go2_Teach_Repeat mode={self.mode} route={self.route_file}")
    def build_move_request(self, vx: float, vy: float, vyaw: float) -> Request:
        msg = Request()
        msg.header.identity.id = self.msg_id
        self.msg_id += 1
        msg.header.identity.api_id = SPORT_API_ID_MOVE
        msg.header.lease.id = 0
        msg.header.policy.priority = 0
        msg.header.policy.noreply = False
        params = {"x": 0.0 if abs(vx) < 1e-6 else float(vx), "y": 0.0 if abs(vy) < 1e-6 else float(vy), "z": 0.0 if abs(vyaw) < 1e-6 else float(vyaw)}
        msg.parameter = json.dumps(params)
        msg.binary = []
        return msg
    def publish_move(self, vx: float, vy: float, vyaw: float) -> None:
        self.pub.publish(self.build_move_request(vx, vy, vyaw))
    def _quantize(self, val: float, step: float = 0.05) -> float:
        return 0.0 if abs(val) < 1e-6 else round(val / step) * step
    def _on_teach_cmd(self, msg: Twist) -> None:
        if self.mode != "teach":
            return
        now = time.monotonic()
        vx, vy, vyaw = self._quantize(msg.linear.x), self._quantize(msg.linear.y), self._quantize(msg.angular.z)
        self.publish_move(vx, vy, vyaw)
        sample = (vx, vy, vyaw)
        if self.active_seg is None:
            self.active_seg = {"label": f"seg_{len(self.recorded)}", "vx": vx, "vy": vy, "vyaw": vyaw, "duration": 0.0}
            self.last_teach_time = now
            return
        dt = max(0.0, now - (self.last_teach_time or now))
        self.last_teach_time = now
        prev = (self.active_seg["vx"], self.active_seg["vy"], self.active_seg["vyaw"])
        if sample == prev:
            self.active_seg["duration"] += dt
        else:
            if self.active_seg["duration"] >= self.min_segment_sec:
                self.recorded.append(self.active_seg)
            self.active_seg = {"label": f"seg_{len(self.recorded)}", "vx": vx, "vy": vy, "vyaw": vyaw, "duration": dt}
    def _peak_signed(self, vals, deadband):
        best = 0.0
        for v in vals:
            if abs(v) > abs(best): best = v
        return best if abs(best) >= deadband else 0.0
    def _record_sample(self, vx: float, vy: float, vyaw: float, now: float) -> None:
        qx, qy, qz = self._quantize(vx), self._quantize(vy), self._quantize(vyaw)
        if self.active_seg is None:
            self.active_seg = {"label": f"seg_{len(self.recorded)}", "vx": qx, "vy": qy, "vyaw": qz, "duration": 0.0}
            self.last_teach_time = now; return
        dt = max(0.0, now - (self.last_teach_time or now)); self.last_teach_time = now
        stop_now = (qx == 0.0 and qy == 0.0 and qz == 0.0)
        stop_prev = (self.active_seg["vx"] == 0.0 and self.active_seg["vy"] == 0.0 and self.active_seg["vyaw"] == 0.0)
        close = (not stop_now and not stop_prev and abs(qx-self.active_seg["vx"])<=0.10 and abs(qy-self.active_seg["vy"])<=0.10 and abs(qz-self.active_seg["vyaw"])<=0.10)
        if (stop_now and stop_prev) or close:
            self.active_seg["duration"] += dt
        else:
            if self.active_seg["duration"] >= self.min_segment_sec: self.recorded.append(self.active_seg)
            self.active_seg = {"label": f"seg_{len(self.recorded)}", "vx": qx, "vy": qy, "vyaw": qz, "duration": dt}

    def _on_sport_state(self, msg: SportModeState) -> None:
        if self.mode != "record_state":
            return
        now = time.monotonic()
        pos = list(msg.position) if len(msg.position) >= 2 else [0.0, 0.0]
        rpy = list(msg.imu_state.rpy) if len(msg.imu_state.rpy) >= 3 else [0.0, 0.0, 0.0]
        yaw = float(rpy[2])
        vel = list(msg.velocity) if len(msg.velocity) >= 2 else [0.0, 0.0]
        gyro = list(msg.imu_state.gyroscope) if len(msg.imu_state.gyroscope) >= 3 else [0.0, 0.0, 0.0]
        if not hasattr(self, "_win_t"):
            self._win_t, self._win_p, self._win_y = now, pos, yaw
            self._win_vx, self._win_vy, self._win_vyaw = [], [], []
            return
        self._win_vx.append(float(vel[0])); self._win_vy.append(float(vel[1])); self._win_vyaw.append(float(gyro[2]))
        dt = now - self._win_t
        if dt < 0.25: return
        dx, dy = pos[0]-self._win_p[0], pos[1]-self._win_p[1]
        dyaw = math.atan2(math.sin(yaw-self._win_y), math.cos(yaw-self._win_y))
        c, sy = math.cos(yaw), math.sin(yaw)
        dvx, dvy, dvyaw = (c*dx+sy*dy)/dt, (-sy*dx+c*dy)/dt, dyaw/dt
        vx = self._peak_signed([dvx] + self._win_vx, 0.05)
        vy = dvy if abs(dvy) >= 0.12 else 0.0
        vyaw = dvyaw if abs(dvyaw) >= 0.18 else 0.0
        self._win_t, self._win_p, self._win_y = now, pos, yaw
        self._win_vx, self._win_vy, self._win_vyaw = [], [], []
        self.last_state_time = now
        self._record_sample(vx, vy, vyaw, now)

    def save_route(self) -> None:
        if self.active_seg and self.active_seg["duration"] >= self.min_segment_sec:
            self.recorded.append(self.active_seg)
            self.active_seg = None
        os.makedirs(os.path.dirname(self.route_file) or ".", exist_ok=True)
        with open(self.route_file, "w", encoding="utf-8") as f:
            json.dump(self.recorded, f, indent=2)
        self.get_logger().info(f"Saved {len(self.recorded)} segments to {self.route_file}")
    def _load_route(self) -> None:
        with open(self.route_file, "r", encoding="utf-8") as f:
            data = json.load(f)
        if not isinstance(data, list):
            raise ValueError("Route JSON must be a list")
        self.replay_route = data
        self.replay_idx = 0
        self.replay_start = time.monotonic()
    def _tick(self) -> None:
        if self.mode == "idle":
            self.publish_move(0.0, 0.0, 0.0)
            return
        if self.mode == "teach":
            if self.last_teach_time is None or (time.monotonic() - self.last_teach_time) > 0.25:
                self.publish_move(0.0, 0.0, 0.0)
            return
        if self.mode == "record_state":
            return
        if self.mode == "repeat":
            if self.replay_idx >= len(self.replay_route):
                self.publish_move(0.0, 0.0, 0.0)
                self.get_logger().info("Replay complete.")
                self.timer.cancel()
                return
            seg = self.replay_route[self.replay_idx]
            self.publish_move(float(seg.get("vx", 0.0)), float(seg.get("vy", 0.0)), float(seg.get("vyaw", 0.0)))
            if (time.monotonic() - self.replay_start) >= float(seg.get("duration", 0.0)):
                self.replay_idx += 1
                self.replay_start = time.monotonic()

def main(args: Optional[List[str]] = None) -> None:
    rclpy.init(args=args)
    node = Go2TeachRepeat()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.mode in ("teach", "record_state"):
            node.save_route()
        node.publish_move(0.0, 0.0, 0.0)
        node.destroy_node()
        rclpy.shutdown()
