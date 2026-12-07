#!/usr/bin/env python3
import os
import signal
import subprocess
import sys
import threading
import time

# [agilex LIMO (ROS1 Melodic) 전용] localization + global path 준비 + global path 발행을 한 번에
#   python3 localglobal_agilex.py 지도            # 지도: 이름(q2_map) 또는 .yaml 경로
#
# 먼저 켜 둘 것 (다른 터미널):
#   roslaunch limo_bringup limo_start.launch      # 로봇 드라이버 + 라이다 (/scan, /odom, odom->base_link)
#
# 하는 일:
#   0) odom -> base_link TF 가 없으면 robot_pose_ekf 실행 (agilex 기본 상태는 없음)
#   1) localization (ROS1 map_server + amcl)
#        rosrun map_server map_server <지도.yaml>
#        rosrun amcl amcl scan:=/scan (초기 위치 0,0,0 / 차동 오도메트리 모델 / base_link, odom, map)
#      초기 위치는 (0, 0, 0) = 매핑을 시작한 자리. 다르면 RViz 2D Pose Estimate 로 지정
#   2) global path 준비
#      - Raceline-Optimization 이 있으면 python3 global_path_maker.py 로 새로 생성
#      - 없으면(agilex LIMO 기본) 이 폴더의 global_path.csv 를 그대로 사용
#        -> 노트북에서 같은 지도로 만든 global_path.csv 를 이 폴더에 복사해 두어야 함
#   3) python3 global_path_publisher_agilex.py (계속 켜 둠)
# localization 이 이미 켜져 있으면 다시 켜지 않음. Ctrl+C 한 번이면 이 스크립트가 켠 것 모두 종료

WS_DIR = os.path.dirname(os.path.abspath(__file__))
GLOBAL_PATH_CSV = os.path.join(WS_DIR, 'global_path.csv')
READY_TIMEOUT = 30.0

AMCL_PARAMS = [
    '_odom_model_type:=diff',
    '_base_frame_id:=base_link',
    '_odom_frame_id:=odom',
    '_global_frame_id:=map',
    '_use_map_topic:=true',
    '_initial_pose_x:=0.0',
    '_initial_pose_y:=0.0',
    '_initial_pose_a:=0.0',
    '_min_particles:=500',
    '_max_particles:=3000',
    '_laser_min_range:=0.1',
    '_laser_max_range:=8.0',
    '_update_min_d:=0.05',
    '_update_min_a:=0.1',
    '_transform_tolerance:=0.5',
]

# agilex LIMO 기본 상태(limo_start.launch)에서는 odom -> base_link TF 가 없음 (pub_odom_tf 기본 false)
# AgileX 의 limo_amcl.launch / limo_gmapping.launch 와 같은 설정으로 robot_pose_ekf 를 켜서 만들어 줌
EKF_CMD = ['rosrun', 'robot_pose_ekf', 'robot_pose_ekf',
           '_output_frame:=odom', '_base_footprint_frame:=base_link']

procs = []


def log(msg):
    print('\n[localglobal_agilex] ' + msg, flush=True)


def output(cmd):
    # 명령 출력 (종료 코드와 상관없이: 'timeout 4 rosrun tf tf_echo' 는 정상이어도 4초 뒤 실패 코드로 끝남)
    try:
        return subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                              universal_newlines=True, timeout=15).stdout or ''
    except Exception:
        return ''


def find_map(arg):
    name = os.path.expanduser(arg)
    if not name.endswith('.yaml'):
        name += '.yaml'
    if os.path.isabs(name):
        candidates = [name]
    else:
        candidates = [os.path.join(d, name) for d in (WS_DIR, os.path.expanduser('~'), os.getcwd())]
    for path in candidates:
        if os.path.isfile(path):
            return os.path.abspath(path), candidates
    return None, candidates


def odom_tf_ok():
    out = output(['timeout', '4', 'rosrun', 'tf', 'tf_echo', 'odom', 'base_link'])
    return 'Translation' in out


def raceline_available():
    for d in (os.environ.get('LIMO_RACELINE_DIR'),
              os.path.join(os.path.dirname(WS_DIR), 'Raceline-Optimization'),
              os.path.expanduser('~/Raceline-Optimization')):
        if d and os.path.isdir(d):
            return True
    return False


def start(cmd, prefix):
    p = subprocess.Popen(cmd, cwd=WS_DIR, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                         universal_newlines=True, bufsize=1, preexec_fn=os.setsid)
    procs.append(p)

    def pump():
        for line in p.stdout:
            sys.stdout.write('[{}] {}'.format(prefix, line))
            sys.stdout.flush()

    threading.Thread(target=pump, daemon=True).start()
    return p


def stop_all():
    for p in reversed(procs):
        if p.poll() is None:
            try:
                os.killpg(p.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
    deadline = time.time() + 8.0
    for p in reversed(procs):
        try:
            p.wait(timeout=max(0.1, deadline - time.time()))
        except subprocess.TimeoutExpired:
            try:
                os.killpg(p.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass


def main():
    if len(sys.argv) < 2:
        print('사용법: python3 localglobal_agilex.py 지도이름_또는_지도.yaml경로\n'
              '  예) python3 localglobal_agilex.py q2_map')
        sys.exit(1)

    map_yaml, candidates = find_map(sys.argv[1])
    if map_yaml is None:
        log('지도를 찾을 수 없습니다. 확인한 위치:\n  ' + '\n  '.join(candidates))
        sys.exit(1)
    map_name = os.path.splitext(os.path.basename(map_yaml))[0]

    nodes = output(['rosnode', 'list'])
    if not nodes:
        log('ROS master 에 연결할 수 없습니다. 먼저 로봇을 켜세요:\n  roslaunch limo_bringup limo_start.launch')
        sys.exit(1)
    topics = output(['rostopic', 'list']).split()
    if '/scan' not in topics or '/odom' not in topics:
        log('주의: /scan 또는 /odom 이 안 보입니다. 로봇 드라이버가 켜져 있는지 확인하세요.')

    # ---------------- 1) localization ----------------
    if '/amcl' in nodes.split() or 'amcl/amcl' in output(['ps', '-eo', 'cmd']):
        log('localization(amcl) 이 이미 켜져 있어서 다시 켜지 않습니다.')
    else:
        if odom_tf_ok():
            log('odom -> base_link TF 확인')
        else:
            log('odom -> base_link TF 가 없어서 robot_pose_ekf 를 켭니다 (AgileX launch 와 같은 설정)')
            start(EKF_CMD, 'ekf')
            t0 = time.time()
            while not odom_tf_ok():
                if time.time() - t0 > 15.0:
                    log('robot_pose_ekf 를 켰지만 odom -> base_link TF 가 안 나옵니다.\n'
                        '  대신 로봇을 이렇게 켜 보세요: roslaunch limo_bringup limo_start.launch pub_odom_tf:=true')
                    stop_all()
                    sys.exit(1)
                time.sleep(1.0)
            log('odom -> base_link TF 확인')

        log('[1/3] localization 시작 (map_server + amcl): ' + map_yaml)
        start(['rosrun', 'map_server', 'map_server', map_yaml, '__name:=map_server'], 'map_server')
        # [수정] AgileX 가 이 로봇에 맞춰 둔 AMCL 설정(limo_bringup/param/amcl_params_omni.yaml)을 먼저 불러오고
        # 초기 위치만 덧붙임 (임의로 정한 값은 코너에서 위치 오차가 1 m 가까이 튐). 파일이 없으면 기존 값 사용
        agx = os.path.join(output(['rospack', 'find', 'limo_bringup']).strip(), 'param', 'amcl_params_omni.yaml')
        if os.path.isfile(agx):
            subprocess.call(['rosparam', 'load', agx, '/amcl'])
            log('AMCL 설정: ' + agx + ' (AgileX 기본값)')
            amcl_params = ['_initial_pose_x:=0.0', '_initial_pose_y:=0.0', '_initial_pose_a:=0.0']
        else:
            log('AgileX AMCL 설정 파일이 없어서 기본값 사용')
            amcl_params = AMCL_PARAMS
        start(['rosrun', 'amcl', 'amcl', 'scan:=/scan'] + amcl_params, 'amcl')

        t0 = time.time()
        while True:
            nodes = output(['rosnode', 'list']).split()
            # map_server 는 이름 뒤에 숫자가 붙을 수 있음 (예: /map_server_1796...)
            if any(n.startswith('/amcl') for n in nodes) and any(n.startswith('/map_server') for n in nodes):
                break
            if any(p.poll() is not None for p in procs):
                log('localization 실행 실패 -> 종료합니다.')
                stop_all()
                sys.exit(1)
            if time.time() - t0 > READY_TIMEOUT:
                log('{:.0f}초 안에 localization 이 켜지지 않았습니다 -> 종료합니다.'.format(READY_TIMEOUT))
                stop_all()
                sys.exit(1)
            time.sleep(0.5)
        time.sleep(2.0)
        log('localization 작동 중 (초기 위치 (0, 0, 0). 다르면 RViz 2D Pose Estimate 로 지정)')

    # ---------------- 2) global path 준비 ----------------
    maker = os.path.join(WS_DIR, 'global_path_maker.py')
    if raceline_available() and os.path.isfile(maker):
        log('[2/3] global path 생성: ' + map_name)
        if subprocess.call(['python3', maker, map_name], cwd=WS_DIR) != 0:
            log('global path 생성 실패 -> 종료합니다.')
            stop_all()
            sys.exit(1)
    elif os.path.isfile(GLOBAL_PATH_CSV):
        log('[2/3] Raceline-Optimization 이 없어서 기존 경로를 사용합니다: {}\n'
            '  (같은 지도로 노트북에서 만든 global_path.csv 인지 확인하세요)'.format(GLOBAL_PATH_CSV))
    else:
        log('[2/3] global_path.csv 가 없습니다.\n'
            '  노트북 컨테이너에서 이 지도로 global_path_maker.py 를 돌려 만든 global_path.csv 를\n'
            '  이 폴더({})에 복사한 뒤 다시 실행하세요.'.format(WS_DIR))
        stop_all()
        sys.exit(1)

    # ---------------- 3) global path 발행 ----------------
    log('[3/3] global path 발행 시작 (Ctrl+C 로 모두 종료)')
    pub = start(['python3', os.path.join(WS_DIR, 'global_path_publisher_agilex.py')], 'global_path')

    while True:
        time.sleep(0.5)
        if pub.poll() is not None:
            log('global_path_publisher 가 종료됐습니다 -> 모두 종료합니다.')
            break
        if any(p.poll() is not None for p in procs if p is not pub):
            log('localization 이 종료됐습니다 -> 모두 종료합니다.')
            break

    stop_all()


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        log('Ctrl+C -> 모두 종료합니다.')
        stop_all()
