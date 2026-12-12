import os
import sys

# mapping.py / pure_pursuit.py 같은 기본 이름으로 실행했을 때 로봇을 알아서 구분
#   agilex LIMO (ROS1 Melodic)  -> 이름_agilex.py
#   LIMO Pro (~/wego_ws 있음)    -> 이름_limopro.py
#   그 외 (노트북 / Gazebo)      -> 원래 파일 그대로 실행


def robot():
    if os.path.isdir('/opt/ros/melodic'):
        return 'agilex'
    if os.path.isdir(os.path.expanduser('~/wego_ws')):
        return 'limopro'
    return None


def redirect(script):
    r = robot()
    if r is None:
        return
    base = os.path.splitext(os.path.abspath(script))[0]
    target = base + '_' + r + '.py'
    if os.path.isfile(target):
        print('[{}] {} 감지 -> {}'.format(os.path.basename(script),
              'agilex LIMO' if r == 'agilex' else 'LIMO Pro', os.path.basename(target)), flush=True)
        os.execv(sys.executable, [sys.executable, target] + sys.argv[1:])
