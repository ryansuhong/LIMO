#!/usr/bin/env python3
import os
import subprocess
import sys

# [agilex LIMO (ROS1) 안에서 실행] RViz 바로 켜기 - 노트북에서 ssh -X agilex@<IP> 로 들어온 창에서
#   python3 rviz_ros1.py          # 매핑 확인 화면 (AgileX gmapping.rviz)
#   python3 rviz_ros1.py drive    # 주행 화면 (지도, 라이다, global path, 회피 경로, AMCL)

DIR = os.path.dirname(os.path.abspath(__file__))

if not os.environ.get('DISPLAY'):
    print('[rviz_ros1] 화면 전달이 없는 접속입니다. 노트북에서 ssh -X agilex@<LIMO IP> 로 다시 들어오세요.')
    sys.exit(1)

if len(sys.argv) > 1 and sys.argv[1] == 'drive':
    cfg = os.path.join(DIR, 'limo_agilex.rviz')
else:
    cfg = '$(rospack find limo_bringup)/rviz/gmapping.rviz'

print('[rviz_ros1] RViz 시작 (창이 뜨기까지 몇 초, 끄려면 창 닫기 또는 Ctrl+C)')
try:
    subprocess.call(['bash', '-c', 'source /opt/ros/melodic/setup.bash; '
                     'source ~/limo_ws/devel/setup.bash 2>/dev/null; exec rviz -d ' + cfg])
except KeyboardInterrupt:
    pass
