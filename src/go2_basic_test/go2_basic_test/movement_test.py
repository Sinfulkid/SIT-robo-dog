import json
import time
import rclpy
from rclpy.node import Node
from unitree_api.msg import Request


SPORT_API_ID_STOP_MOVE = 1009
SPORT_API_ID_MOVE = 1008


class BasicMovementTest(Node):
    def __init__(self):
        super().__init__("go2_basic_movement_test")
        self.pub = self.create_publisher(Request, "/api/sport/request", 10)
        self.msg_id = 1

        # (label, vx [m/s], vy [m/s], vyaw [rad/s], duration_sec)
        # +vx = forward, -vx = backward, +vy = left, -vy = right
        self.sequence = [
            ("FORWARD", 0.20, 0.0, 0.0, 1.2),
            ("STOP_1", 0.0, 0.0, 0.0, 0.8),
            ("BACKWARD", -0.20, 0.0, 0.0, 1.2),
            ("STOP_2", 0.0, 0.0, 0.0, 0.8),
            ("LEFT", 0.0, 0.20, 0.0, 1.2),
            ("STOP_3", 0.0, 0.0, 0.0, 0.8),
            ("RIGHT", 0.0, -0.20, 0.0, 1.2),
            ("STOP_FINAL", 0.0, 0.0, 0.0, 1.0),
        ]

        self.step_idx = 0
        self.step_start = time.monotonic()
        self.timer = self.create_timer(0.05, self.update_motion)
        self.get_logger().info("Starting sequence: FORWARD -> BACKWARD -> LEFT -> RIGHT")

    def build_request(self, api_id: int, params: dict | None = None) -> Request:
        msg = Request()
        msg.header.identity.id = self.msg_id
        self.msg_id += 1
        msg.header.identity.api_id = int(api_id)
        msg.header.lease.id = 0
        msg.header.policy.priority = 0
        msg.header.policy.noreply = False
        msg.parameter = json.dumps(params) if params is not None else ""
        msg.binary = []
        return msg

    def publish_cmd(self, vx: float, vy: float, vyaw: float):
        if abs(vx) < 1e-6 and abs(vy) < 1e-6 and abs(vyaw) < 1e-6:
            msg = self.build_request(SPORT_API_ID_STOP_MOVE, None)
        else:
            params = {
                "x": float(vx),
                "y": float(vy),
                "z": float(vyaw),
            }
            msg = self.build_request(SPORT_API_ID_MOVE, params)
        self.pub.publish(msg)

    def update_motion(self):
        if self.step_idx >= len(self.sequence):
            self.publish_cmd(0.0, 0.0, 0.0)
            self.get_logger().info("Test complete. Robot stopped.")
            self.timer.cancel()
            raise SystemExit(0)

        label, vx, vy, vyaw, duration = self.sequence[self.step_idx]
        elapsed = time.monotonic() - self.step_start
        self.publish_cmd(vx, vy, vyaw)

        if elapsed >= duration:
            self.step_idx += 1
            self.step_start = time.monotonic()
            if self.step_idx < len(self.sequence):
                next_label = self.sequence[self.step_idx][0]
                self.get_logger().info(f"Next phase: {next_label}")


def main(args=None):
    rclpy.init(args=args)
    node = BasicMovementTest()
    try:
        rclpy.spin(node)
    except SystemExit:
        pass
    finally:
        node.publish_cmd(0.0, 0.0, 0.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
