#!/usr/bin/env python3
import os
import signal
import subprocess
import sys

# [agilex LIMO (ROS1 Melodic) 전용] 매핑(gmapping)만 실행 (키보드 조종 없음, 조종기로 운전할 때)
#   python3 mapping_agilex.py
#   python3 mapping_agilex.py cartographer      # gmapping 대신 cartographer
#
# 먼저 켜 둘 것 (다른 터미널):
#   roslaunch limo_bringup limo_start.launch    # 로봇 드라이버 + 라이다
# 아래 명령과 같음:
#   roslaunch limo_bringup limo_gmapping.launch  (또는 limo_cartographer.launch)
# 매핑 + 키보드 조종을 한 번에 하려면: python3 mapping_teleop_agilex.py
# 지도 저장: 다른 터미널에서  python3 map_save_agilex.py 맵이름   (저장한 뒤 여기서 Ctrl+C)

WS_DIR = os.path.dirname(os.path.abspath(__file__))


def output(cmd):
    try:
        return subprocess.check_output(cmd, universal_newlines=True, stderr=subprocess.DEVNULL, timeout=10)
    except Exception:
        return ''


def main():
    method = sys.argv[1] if len(sys.argv) > 1 else 'gmapping'
    launch = 'limo_cartographer.launch' if method.startswith('carto') else 'limo_gmapping.launch'

    if any(p in output(['ps', '-eo', 'cmd']) for p in ('slam_gmapping', 'cartographer_node')):
        print('[mapping_agilex] 매핑(gmapping/cartographer)이 이미 켜져 있습니다. 다시 켜지 않습니다.')
        sys.exit(0)

    topics = output(['rostopic', 'list']).split()
    if '/scan' not in topics or '/odom' not in topics:
        print('[mapping_agilex] 주의: /scan 또는 /odom 이 안 보입니다. 로봇 드라이버를 먼저 켜세요:\n'
              '  roslaunch limo_bringup limo_start.launch', flush=True)

    print('[mapping_agilex] {} 매핑 시작 (조종기로 트랙을 한 바퀴 도세요)\n'
          '  지도 저장: 다른 터미널에서 python3 map_save_agilex.py 맵이름\n'
          '  저장한 뒤 여기서 Ctrl+C 로 종료 (저장 전에 끄면 지도가 사라짐)'.format(launch), flush=True)

    p = subprocess.Popen(['roslaunch', 'limo_bringup', launch], cwd=WS_DIR)
    try:
        p.wait()
    except KeyboardInterrupt:
        p.send_signal(signal.SIGINT)
        try:
            p.wait(timeout=15)
        except subprocess.TimeoutExpired:
            p.kill()


if __name__ == '__main__':
    main()
