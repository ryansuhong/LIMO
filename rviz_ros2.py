#!/usr/bin/env python3
import os
import subprocess
import sys

# [LIMO Pro (ROS2) 안에서 실행] RViz2 바로 켜기 - 노트북에서 ssh -X wego@<IP> 로 들어온 창에서
#   python3 rviz_ros2.py          # 매핑 확인 화면 (WeGo cartographer.rviz)
#   python3 rviz_ros2.py drive    # 주행 화면 (지도, 라이다, global path, 회피 경로, AMCL 위치)

DIR = os.path.dirname(os.path.abspath(__file__))

if not os.environ.get('DISPLAY'):
    print('[rviz_ros2] 화면 전달이 없는 접속입니다. 노트북에서 ssh -X wego@<LIMO Pro IP> 로 다시 들어오세요.')
    sys.exit(1)

cfg = os.path.join(DIR, 'limo_limopro.rviz')
if not (len(sys.argv) > 1 and sys.argv[1] == 'drive'):
    carto = os.path.expanduser('~/wego_ws/src/wego/rviz/cartographer.rviz')
    if os.path.isfile(carto):
        cfg = carto

print('[rviz_ros2] RViz2 시작 (창이 뜨기까지 몇 초, 끄려면 창 닫기 또는 Ctrl+C)')
try:
    subprocess.call(['bash', '-c', 'source /opt/ros/humble/setup.bash; '
                     'source ~/wego_ws/install/setup.bash 2>/dev/null; exec rviz2 -d "' + cfg + '"'])
except KeyboardInterrupt:
    pass
