import os
import signal
import subprocess
import sys

# [LIMO Pro (실제 로봇)] 매핑(cartographer)만 실행 (키보드 조종 없음, 로봇 조종기로 운전할 때)
#   python3 mapping_limopro.py
#
# 먼저 켜 둘 것 (다른 터미널):
#   ros2 launch wego teleop_launch.py          # 로봇 드라이버 + 라이다 + EKF
# 아래 명령과 같음:
#   ros2 launch wego cartographer_launch.py    # WeGo 가 LIMO Pro 에 맞춰 둔 cartographer 매핑
# 매핑 + 키보드 조종을 한 번에 하려면: python3 mapping_teleop_limopro.py
# 지도 저장: 다른 터미널에서  python3 map_save.py 맵이름   (저장한 뒤 여기서 Ctrl+C)

WS_DIR = os.path.dirname(os.path.abspath(__file__))


def carto_env():
    # WeGo cartographer_launch.py 는 화면이 있으면(ssh -X) 자기 RViz 를 항상 같이 켬
    # -> 매핑만 켜도록 그 launch 에는 화면 전달을 뺌 (RViz 는 따로: python3 rviz_ros2.py mapping)
    env = dict(os.environ)
    env.pop('DISPLAY', None)
    return env


def topic_exists(name):
    try:
        out = subprocess.run(['ros2', 'topic', 'list'], capture_output=True, text=True, timeout=10).stdout
    except subprocess.TimeoutExpired:
        return True
    return name in out.split()


def main():
    out = subprocess.run(['ps', '-eo', 'cmd'], capture_output=True, text=True).stdout
    if any(('cartographer_node' in l or 'slam_toolbox_node' in l) for l in out.splitlines()):
        print('[mapping_limopro] 매핑(cartographer/slam_toolbox)이 이미 켜져 있습니다. 다시 켜지 않습니다.')
        sys.exit(0)

    if not topic_exists('/scan') or not topic_exists('/odom'):
        print('[mapping_limopro] 주의: /scan 또는 /odom 이 안 보입니다. 로봇 드라이버를 먼저 켜세요:\n'
              '  ros2 launch wego teleop_launch.py', flush=True)

    print('[mapping_limopro] cartographer 매핑 시작 (조종기로 트랙을 한 바퀴 도세요)\n'
          '  지도 저장: 다른 터미널에서 python3 map_save.py 맵이름\n'
          '  저장한 뒤 여기서 Ctrl+C 로 종료 (저장 전에 끄면 지도가 사라짐)', flush=True)
    p = subprocess.Popen(['ros2', 'launch', 'wego', 'cartographer_launch.py'], cwd=WS_DIR, env=carto_env())
    try:
        p.wait()
    except KeyboardInterrupt:
        # 매핑까지 확실히 종료 (Ctrl+C 가 이 스크립트에만 간 경우 대비)
        p.send_signal(signal.SIGINT)
        try:
            p.wait(timeout=10)
        except subprocess.TimeoutExpired:
            p.kill()


if __name__ == '__main__':
    main()
