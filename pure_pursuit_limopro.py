import math
import os
import sys
import time

import rclpy
from ackermann_msgs.msg import AckermannDrive
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool

# [LIMO Pro (실제 로봇, 애커만 조향) 전용] pure_pursuit.py 를 그대로 쓰고 아래만 바꿈
#   python3 pure_pursuit_limopro.py                                  # 최고 속도 0.6 m/s
#   python3 pure_pursuit_limopro.py --ros-args -p v_max:=0.4          # 최고 속도 지정
#   python3 pure_pursuit_limopro.py q1                                # 장애물 회피 없이 주행만 (Q1)
# 장애물 회피(local_path_planner_limopro.py)를 같은 파라미터로 같이 켬 (start_local.py)
#
# 1) 명령 출력: /cmd_vel(Twist) 대신 /limo/ack_cmd(AckermannDrive) 로 바로 보냄
#    조향각 = atan(축간거리 x 회전속도 / 속도), 최대 0.48 rad  (cmd_to_ack.py 와 같은 변환)
#    -> cmd_to_ack.py 를 따로 켤 필요 없음
# 2) 제자리 회전(속도 0, 회전만) 명령은 애커만 차량이 못 하므로
#    천천히 후진(CREEP_SPEED)하면서 같은 방향으로 돌도록 바꿈
# 3) Gazebo 4륜 스키드용 회전 보상(4배, 적응 보상, 회전 피드백)은 모두 끔 (실제 조향은 명령대로 돎)
# 4) 속도를 실제 로봇용으로 낮춤 (v_max 기준)
# 5) use_sim_time 기본값 false
#
# 장애물 감지는 pure_pursuit.py 와 같이 이 파일에 없음 (local_path_planner_limopro.py 담당)

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pure_pursuit import SwitchingPurePursuit  # noqa: E402

WHEELBASE = 0.2       # 앞뒤 바퀴 사이 거리 (m)
MAX_STEER = 0.48      # 최대 조향각 (rad)
CREEP_SPEED = 0.10    # 제자리 회전 대신 후진하며 돌 때 속도 (m/s)


class LocalizationGate:
    # [추가] relocalizer 가 '위치를 잃음'(/localization_ok = false)이라고 하면 정지 명령만 보냄
    # (시험 중 차를 다른 곳에 옮겼을 때 틀린 위치로 달리지 않게, 위치를 다시 찾으면 바로 재개)
    # relocalizer 가 안 켜져 있으면 아무 영향 없음
    def __init__(self, node, inner):
        self.inner = inner
        self.node = node
        self.ok = True
        self.stamp = 0.0
        self.stopped = False
        node.create_subscription(Bool, '/localization_ok', self.on_ok, 10)

    def on_ok(self, msg):
        self.ok = bool(msg.data)
        self.stamp = time.time()

    def publish(self, twist):
        lost = (not self.ok) and time.time() - self.stamp < 2.0
        if lost != self.stopped:
            self.stopped = lost
            self.node.get_logger().info('위치를 잃음 -> 정지 (relocalizer 가 다시 찾는 중)' if lost
                                        else '위치 다시 잡힘 -> 주행 재개')
        self.inner.publish(Twist() if lost else twist)


class AckermannOutput:
    # pure_pursuit.py 가 self.pub.publish(Twist) 하는 자리를 그대로 받아 애커만 명령으로 바꿔 보냄
    def __init__(self, node):
        self.pub = node.create_publisher(AckermannDrive, '/limo/ack_cmd', 10)

    def publish(self, twist):
        v = float(twist.linear.x)
        w = float(twist.angular.z)

        if abs(v) < 0.03:
            if abs(w) > 0.1:
                v = -CREEP_SPEED        # 제자리 회전 -> 천천히 후진하며 회전
            else:
                v = 0.0

        if abs(v) < 0.03:
            steer = 0.0
        else:
            steer = math.atan(WHEELBASE * w / v)

        out = AckermannDrive()
        out.speed = v
        out.steering_angle = max(-MAX_STEER, min(MAX_STEER, steer))
        self.pub.publish(out)


class LimoProPurePursuit(SwitchingPurePursuit):

    def __init__(self):
        super().__init__()

        # 출력: /limo/ack_cmd
        self.pub = LocalizationGate(self, AckermannOutput(self))

        # 속도 (실제 로봇용)
        v_max = float(self.declare_parameter('v_max', 0.6).value)
        self.global_speed = v_max
        self.turn_speed = 0.75 * v_max
        self.min_global_speed = 0.10
        self.local_max_speed = min(0.5, v_max)
        self.local_turn_speed = min(0.35, v_max)
        self.passed_turn_speed = min(0.35, v_max)
        self.local_speed = 0.25
        self.local_kappa_speed = 0.25

        # Gazebo 스키드용 회전 보상 끄기 (명령한 만큼 조향)
        self.turn_gain = 1.0
        self.turn_ratio = 1.0
        self.turn_ratio_min = 1.0
        self.turn_ratio_max = 1.0
        self.local_turn_offset = 0.0
        self.local_gain_slow = 1.0
        self.local_gain_fast = 1.0
        self.fb_ki = 0.0
        self.fb_kd = 0.0
        self.fb_int_max = 0.0

        self.get_logger().info(
            f'LIMO Pro 모드: /limo/ack_cmd 출력, 최고 속도 {v_max:.2f} m/s, '
            f'최대 조향 {MAX_STEER:.2f} rad, 회전 보상 끔'
        )

    # stop() 은 pure_pursuit.py 그대로: self.pub.publish(Twist()) -> 속도 0, 조향 0 으로 보냄


def main(args=None):
    from start_local import start_local_planner
    ros_args = sys.argv[sys.argv.index('--ros-args'):] if '--ros-args' in sys.argv else []
    start_local_planner('local_path_planner_limopro.py', ros_args,
                        ['ros2', 'topic', 'echo', '--once', '/avoid_status'])

    # 실제 로봇: use_sim_time 기본값 false
    if args is None:
        args = list(sys.argv)
        if not any('use_sim_time' in a for a in args):
            if '--ros-args' in args:
                args += ['-p', 'use_sim_time:=false']
            else:
                args += ['--ros-args', '-p', 'use_sim_time:=false']

    rclpy.init(args=args)
    node = LimoProPurePursuit()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
