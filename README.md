# LIMO 자율주행 (Q1 경로 추종 / Q2 장애물 회피)

WeGo LIMO Pro(ROS2 Humble, 애커만 조향)에서 지도 위 global path를 따라 달리면서 장애물을 피하는 코드다.
작성: 홍수민 (12234007)

## 시험 실행 순서 (LIMO Pro)

### 1. 준비 (인터넷 연결된 상태)

```bash
cd ~
git clone https://github.com/ryansuhong/LIMO.git
cd ~/LIMO
python3 install_raceline.py        # 한 번만: global path 생성용 파이썬 패키지 설치 (인터넷 필요, 몇 분)
python3 install_driver_patch.py    # 한 번만: 드라이버 조향 제한 28도 -> 42도 (반드시 로봇 켜기 전에)
```

### 2. 지도 넣기 (USB로 받은 파일)

- USB의 `맵이름.pgm`, `맵이름.yaml` **두 파일 모두** `~/LIMO/` 폴더 안에 넣는다 (파일 관리자에서 드래그). 파일 이름은 바꾸지 않는다.
- 터미널로 넣을 때:

```bash
ls /media/$USER/                                   # USB 이름 확인
cp /media/$USER/USB이름/*.pgm /media/$USER/USB이름/*.yaml ~/LIMO/
```

- 확인: `grep image ~/LIMO/맵이름.yaml` -> `image: 맵이름.pgm` 처럼 파일 이름만 나와야 한다.
  `/home/...` 같은 전체 경로가 나오면 그 줄을 `image: 맵이름.pgm` 으로 고친다 (`gedit ~/LIMO/맵이름.yaml`).

### 3. 주행 (여기부터 인터넷 꺼도 됨)

각각 **새 터미널**에서, 터미널마다 먼저 `cd ~/LIMO`

| 순서 | 할 일 | 명령 |
|---|---|---|
| 1 | 로봇 켜기 (항상 먼저, 계속 켜 둠) | `ros2 launch wego teleop_launch.py` |
| 2 | RViz | `python3 rviz.py` |
| 3 | localization + global path | `python3 localglobal.py 맵이름` (예: `exam_map.pgm`, `exam_map.yaml` 이면 `python3 localglobal.py exam_map`) |
| 4 | 처음 위치 지정 | localglobal 실행 뒤 RViz 에서 **2D Pose Estimate** 로 로봇 위치와 방향 클릭 |
| 5 | 주행 (반시계 방향) | `python3 pure_pursuit.py` |
| 5 | 주행 (시계 방향) | `python3 pure_pursuit.py --ros-args -p direction:=-1` |

- `localglobal.py` 를 새 지도로 처음 실행하면 경로 계산에 10초~1분 걸린다. 경로가 RViz 에 보이면 다음으로 넘어간다.
- 장애물 회피 노드는 `pure_pursuit.py` 가 같이 켠다. 멈출 때는 `Ctrl+C`.
- 최고 속도는 기본 1.0 m/s. 바꾸려면 `--ros-args -p v_max:=0.8` (방향과 같이 쓸 때: `--ros-args -p direction:=-1 -p v_max:=0.8`)

### 4. 시험 끝난 뒤 LIMO 정리

```bash
cd ~
python3 ~/LIMO/cleanup.py          # y 입력: 드라이버 원래대로(28도) + 설치한 패키지/코드/로그 삭제
```

정리 후 **LIMO 를 재부팅**한다 (드라이버 설정이 원래대로 적용됨).

## 노드 구성

| 실행 | 켜지는 것 | 역할 |
|---|---|---|
| `localglobal.py` | nav2 AMCL + map_server | 지도 위 위치 추정 (설정 `nav2_params_limopro.yaml`) |
| | `global_path_maker.py` (`robot_path.py`) | 지도에서 트랙 폭을 뽑아 최소 곡률 global path 생성 (Raceline-Optimization 사용) |
| | `global_path_publisher.py` | `/global_path` 발행 |
| | `relocalizer.py` | 라이다 스캔-지도 일치도로 위치를 감시, 틀어지면 근처를 탐색해 `/initialpose` 로 AMCL 보정 |
| `pure_pursuit.py` | `pure_pursuit_limopro.py` | Pure Pursuit 경로 추종, 애커만 조향 명령(`/cmd_vel`) 출력 |
| | `local_path_planner_limopro.py` | 라이다로 경로 위 장애물 감지 -> 격자 경로(Dijkstra) + DWA 원호로 회피 경로(`/local_path`) 생성 |

공통 알고리즘은 `pure_pursuit.py`, `local_path_planner.py` 에 있고, `*_limopro.py` 는 LIMO Pro 에 맞춘 값(애커만 회전 반경, 조향 보정, 속도)만 바꾼다.
기본 이름(`pure_pursuit.py`, `localglobal.py` 등)으로 실행하면 `robot_select.py` 가 LIMO Pro 를 감지해 `*_limopro.py` 를 실행한다.
파일들이 같은 폴더에 있다고 보고 불러오므로 폴더 구조를 바꾸지 않는다.

외부 코드: `Raceline-Optimization/` (TUM FTM global_racetrajectory_optimization 기반, LGPL-3.0, `LICENSE` 포함)

---

# 참고: Gazebo 와 예전 정리

아래는 개발 중에 쓰던 정리다. 시험은 위의 "시험 실행 순서"만 보면 된다.

## 받기

```bash
git clone https://github.com/ryansuhong/LIMO.git
cd LIMO
```

## Gazebo (노트북, ROS2 Humble Docker 컨테이너)

터미널마다 먼저 `source /opt/ros/humble/setup.bash`

| 단계 | 명령 |
|---|---|
| Gazebo | `ros2 launch limo_car roboracer_sim.launch.py world:=<월드파일 경로>` |
| 매핑만 | `python3 mapping.py` |
| 매핑 + 키보드 조종 | `python3 mapping_teleop.py` |
| 지도 저장 | `python3 map_save.py 맵이름` |
| localization만 | `ros2 launch localization.py map_name:=맵이름` |
| localization + global path | `python3 localglobal.py 맵이름` |
| global path만 | `python3 global_path_maker.py 맵이름 && python3 global_path_publisher.py` |
| 장애물 회피 (Q2) | `python3 local_path_planner.py` |
| 주행 | `python3 pure_pursuit.py` |

`global_path_maker.py`는 Raceline-Optimization이 있는 환경(노트북 컨테이너)에서만 동작한다.

## LIMO Pro (WeGo, ROS2 Humble, 애커만 조향)

> LIMO 안에서는 `mapping.py`, `mapping_teleop.py`, `map_save.py`, `localglobal.py`, `pure_pursuit.py`, `rviz.py` 가 LIMO Pro 를 알아서 감지해 LIMO Pro 용 파일(`_limopro`)을 실행한다. 노트북에서 치면 원래 Gazebo 버전 그대로다. 예전 이름(`pure_pursuit_limopro.py` 등)도 그대로 동작.
> `git clone` 만 해도 `maps/` 의 지도와 경로로 바로 실행된다: `python3 localglobal.py q2_map`
> 새로 매핑한 지도도 LIMO 안에서 경로를 만들 수 있다 (처음 한 번 `python3 install_raceline.py`, 아래 '실제 로봇에서 global path' 참고).

| 단계 | 명령 |
|---|---|
| 로봇 켜기 (항상 먼저) | `ros2 launch wego teleop_launch.py` |
| 매핑 (조종기 운전) | `python3 mapping.py` |
| 매핑 + 키보드 조종 | `python3 mapping_teleop.py` |
| 지도 저장 | `python3 map_save.py 맵이름` |
| localization + global path | `python3 localglobal.py 맵이름` |
| 주행 + 장애물 회피 (Q2) | `python3 pure_pursuit.py` (회피도 같이 켜짐) |
| 주행만 (Q1) | `python3 pure_pursuit.py q1` |
| (필요할 때) 명령 변환만 | `python3 cmd_to_ack_limopro.py` |

- 속도: `python3 pure_pursuit.py --ros-args -p v_max:=0.6` (기본 1.0, 같이 켜지는 회피에도 같은 값이 들어감. 빠를수록 회피를 더 일찍 시작: 1.0에서 약 2.6 m 앞)
- 주행 노드는 로봇 드라이버가 듣는 토픽(`/limo/ack_cmd` 또는 `/cmd_vel`)을 자동으로 골라 보낸다. 주행 중에는 키보드 조종을 꺼 둔다.

## LIMO Pro: 터미널별 명령 정리

- **hongsumin**: 노트북 터미널 (ssh 안 함)
- **wego**: 노트북에서 `ssh wego@<LIMO Pro IP>` 로 들어간 창, 들어가면 먼저 `cd ~/LIMO`
- **-X wego**: 노트북에서 `ssh -X wego@<LIMO Pro IP>` 로 들어간 창 (RViz 용)

| 단계 | 창 | 명령 |
|---|---|---|
| 로봇 켜기 (계속 켜 둠) | wego | `ros2 launch wego teleop_launch.py` |
| 매핑 + 키보드 조종 | wego | `python3 mapping_teleop.py` (조종기면 `python3 mapping.py`) |
| 매핑 화면 | -X wego | 매핑을 `-X` 창에서 켜면 RViz 가 자동으로 뜸 (안 띄우려면 뒤에 `norviz`, 따로 켜기: `python3 rviz.py mapping`) |
| 지도 저장 | wego (새 창) | `python3 map_save.py q2_map` -> 저장 후 매핑 창과 RViz 종료 |
| localization + global path | **hongsumin** | `cd ~/ws_limo_humble && python3 localglobal_limopro.py q2_map` |
| 주행 화면 | -X wego | `python3 rviz.py` (global path, local path, 2D Pose Estimate 포함) |
| 주행 + 장애물 회피 (Q2) | wego | `python3 pure_pursuit.py` (회피도 같이 켜짐, Q1 은 뒤에 `q1`) |

- (예전 방식) LIMO 에서 `install_raceline.py` 를 안 했으면 경로를 못 만든다. 그때는 노트북에서 같은 `localglobal_limopro.py` 를 치면 지도를 노트북으로 가져와 경로를 만들고, LIMO 로 보낸 뒤 LIMO 에서 localization + 경로 발행을 켠다.
  IP 가 다르면 `--host wego@172.20.10.x`, 같은 지도로 다시 켤 때는 `--skip-path`.
- 단축 명령: LIMO Pro 에서 한 번 `bash ~/LIMO/install_limopro_shortcuts.sh` -> `rviz-limo`, `rviz-limo mapping`

## 자동 위치 재추정 (차를 중간에 옮겨도 위치 다시 찾기)

`relocalizer.py` - `localglobal.py` 가 자동으로 같이 켠다.

- 0.25초마다 라이다가 지도와 얼마나 맞는지 점수를 매기고, 크게 떨어지면 '위치를 잃음'
  -> 주행은 계속하면서 근처부터, 안 되면 지도 전체(경로 주변)에서 라이다가 가장 잘 맞는 위치/방향을 찾아 AMCL 을 다시 시작 (`/initialpose`)
- 주행 방향(`direction`)은 `pure_pursuit.py` 가 `/path_direction` 으로 알려 주고, 위치를 찾을 때 그 방향을 보는 자세를 우선한다
- 빔이 지나간 빈 공간이 지도에서도 비어 있는지까지 확인해서, 모양이 비슷한 엉뚱한 곳을 걸러낸다 (지도에 없는 장애물은 감점 안 됨)
- 정상일 때도 가끔(8초) 지도 전체를 확인해서 틀린 자리에 굳지 않게 한다
- 시작 위치가 틀려도 같은 방식으로 바로잡는다
- 위치를 잃었을 때 차를 세우려면 `-p stop_when_lost:=true` (기본은 세우지 않음, 장애물 충돌 방지는 라이다 기준이라 위치와 무관)
- Gazebo: `python3 relocalizer.py --ros-args -p use_sim_time:=true` (Gazebo 용 `pure_pursuit.py` 는 멈추지 않고 위치만 바로잡힘)

## 실제 로봇에서 global path (LIMO 안에서 만들기)

Raceline-Optimization 코드가 이 저장소(`Raceline-Optimization/`)에 들어 있어서, 패키지만 설치하면 LIMO 안에서 경로를 만든다.

```
python3 install_raceline.py       # 처음 한 번 (인터넷 필요, 몇 분)
python3 localglobal.py 새지도이름   # localization + LIMO 안에서 경로 생성 + 발행
```

- 경로 계산은 10초~1분 정도. 방이 넓으면 폭을 1.0 -> 0.8 -> 0.7 -> 0.6 -> 0.5 m 로 줄여 가며 자동 재시도
- `maps/<로봇>/` 에 있는 지도(예: `q2_map`)는 같이 저장된 경로를 바로 사용 (계산 안 함)
- 패키지가 없으면 예전처럼 이 폴더의 `global_path.csv` 를 사용 (노트북에서 `python3 localglobal_limopro.py 지도` 로 만들어 보내기도 그대로 가능)
- 설치 내용: numpy<2, scipy<1.16, matplotlib, scikit-image, networkx, PyYAML, Pillow, quadprog, trajectory-planning-helpers 0.79 (사용자 폴더 `~/.local` 에 설치)

## 올리지 않는 것

지도(`*.pgm`, 지도 `.yaml`), `global_path.csv`, 로그, 빌드 결과물은 환경마다 새로 만들기 때문에 저장소에 넣지 않는다.

## 저장된 지도 (maps/)
- `maps/limopro/` : LIMO Pro에서 매핑한 q2_map + global_path.csv (폭 0.8로 생성)
- 지도를 더 올릴 때: `maps/<로봇>/<지도이름>.pgm`, `<지도이름>.yaml`, `<지도이름>_global_path.csv` (q2_map 만 예전 이름 `global_path.csv`)
- `maps/gazebo/` : Gazebo 지도 limo_ackermann_map
- clone/pull만 하면 바로 사용: `python3 localglobal.py q2_map` (홈 폴더에 같은 이름 지도가 있으면 그게 먼저 쓰임)

## 시험 메모

```text
(인터넷 연결하기)
cd ~
git clone https://github.com/ryansuhong/LIMO.git

USB 꽂기
pgm, yaml 파일 둘다 마우스로 드래그 해서 clone한 LIMO 파일에다가 넣기

파일 들어갔는지 확인 (필수 아님)    grep image ~/LIMO/맵이름.yaml   
image: 맵이름.pgm (정상이면 이렇게 나온다)

cd LIMO ( 매 터미널 마다 )
python3 install_driver_patch.py (한번만) 
python3 install_raceline.py     (한번만)
(인터넷 끄기)
로봇 켜기 (항상 먼저)       	ros2 launch wego teleop_launch.py (한번만)

RViz 키기                                          python3 rviz.py

localization + global path	python3 localglobal.py 맵이름	    
(만약 받은 파일이 exam_map.pgm exam_map.yaml 이면 맵 이름에 exam_map 넣으면 된다)
                    
2D estimate 해주기                         (localglobal 하고 난 뒤에)


주행(반시계방향=송도캠에서 했던거)  python3 pure_pursuit.py	
주행(시계방향)                   python3 pure_pursuit.py --ros-args -p direction:=-1

시험 끝나고 난뒤에 LIMO 비우기          python3 ~/LIMO/cleanup.py
```
