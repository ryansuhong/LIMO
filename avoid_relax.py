import math

import numpy as np

# [실제 로봇용] 회피 모드(LOCAL) 들어가고 나오는 기준 완화
# local_path_planner_limopro.py / local_path_planner_agilex.py 에서 사용 (Gazebo 의 local_path_planner.py 는 그대로)
#
# 실측 (LIMO Pro, new_q2_map): 출발하자마자 LOCAL 로 들어가서 끝까지 GLOBAL 로 못 돌아옴
#  - 위치가 0.6~1.0 m 틀어진 동안 지도 벽(칸막이)이 '지도에 없는 새 장애물'로 보여서 LOCAL 진입
#  - 출발 위치가 경로에서 0.8 m 떨어져 있어서 복귀 조건(경로 0.4 m 안)을 만족하지 못함
#  - 0.6 m/s 에서는 복귀 조건이 '앞쪽 2.7 m 안에 장애물 없음'이라 방 안 잡동사니 때문에 계속 막힘
#
# 바꾼 것
#  1) 들어가기: 경로 위 점이 2개 이상 + 3번 연속(약 0.3초) 보여야 LOCAL (라이다 잡음 한 점으로 안 들어감)
#  2) 위치 불량(스캔-지도 오차 큼)일 때는 벽이 장애물처럼 보이므로 0.8 m 안으로 가까울 때만 LOCAL
#     (그동안은 GLOBAL 로 0.3 m/s 감속 주행, 비상정지는 그대로 동작)
#  3) 나오기: 앞쪽 경로 장애물이 '회피 시작 거리'(0.6 m/s 에서 1.9 m) 밖이면 복귀 가능 (기존 2.7 m)
#     경로에서 0.6 m 안이면 복귀 (기존 0.4 m)
#  4) 지도 벽 판정 반경 0.2 -> 0.3 m (위치가 조금 어긋나도 벽을 장애물로 안 봄)
#  7) (12/12) 회피 방향은 넓은 쪽 선호 (격자 경로 clear_pref 0.35 -> 0.6, path_pull 1.0 -> 0.5)
#  5) (12/12) 덜 예민하게: 경로 폭 0.22 m, 비상정지는 점 2개 이상 + 앞 0.10 m (장애물 인정은 점 2개 x 3번 연속 그대로)


class RelaxedAvoidMixin:

    def __init__(self):
        super().__init__()
        # [수정 12/12] 덜 예민하게 (실측: 회피 모드 25초 머묾, 라이다 점 하나로 비상정지 반복)
        self.block_min_points = 2        # 경로 위 장애물로 볼 최소 점 개수
        self.block_confirm = 3           # 연속 감지 횟수, planner 주기 약 0.1초
        self.path_block_margin = 0.22    # 경로에서 이 거리 안의 점만 '경로 위 장애물' (기존 0.30)
        self.emergency_min_points = 2    # 비상정지 영역에 점이 이만큼 있어야 비상정지 (기존 1)
        self.emergency_gap = 0.10        # 차 앞면에서 이 거리 안이 비상정지 영역 (기존 0.13)
        self.loc_bad_start_dist = 0.8    # 위치 불량일 때 LOCAL 진입 거리
        self.return_distance = 0.6       # 경로에서 이 거리 안이면 GLOBAL 복귀 (기존 0.4)
        self.block_count = 0
        # 지도 벽에서 이 거리 안의 스캔 점은 벽으로 봄 (기존 0.2). 위치가 조금 어긋나도 벽을 장애물로 안 봄
        # (global path 는 벽에서 0.4 m 이상 떨어져 있어서 경로 위 장애물 판단에는 영향 없음)
        self.map_wall_radius = 0.3
        # [수정 12/12] 회피 방향: 좁은 쪽보다 넓은 쪽으로 (실측: 왼쪽이 넓은데 오른쪽 좁은 틈(차 옆 0.14 m)으로 감)
        # 격자 경로 비용: 장애물에서 clear_pref 안이면 비쌈 (0.35 -> 0.6), global path 에서 멀어지는 비용 (1.0 -> 0.5)
        self.clear_pref = 0.6
        self.path_pull = 0.5

    def detect_obstacle(self, x, y, yaw, new):
        ahead = self.ahead_path(x, y, self.detect_dist)
        blocked = float('inf')

        if len(new) and len(ahead) >= 2:
            forward, _ = self.to_robot(new, x, y, yaw)
            cand = new[forward > 0]

            if len(cand):
                d = self.segments_distance(cand, ahead[:-1], ahead[1:])
                near = cand[d < self.path_block_margin]

                if len(near) >= self.block_min_points:
                    dist = np.sort(np.hypot(near[:, 0] - x, near[:, 1] - y))
                    # 가까운 쪽에서 N번째 점까지 거리 (한 점짜리 잡음은 무시)
                    blocked = float(dist[self.block_min_points - 1])

        self.blocked_distance = blocked

        start = self.loc_bad_start_dist if self.loc_bad else self.avoid_start_dist
        hit = blocked <= start
        self.block_count = self.block_count + 1 if hit else 0

        # 이미 회피 중이면 바로 인정, 새로 들어갈 때만 연속 감지 필요
        self.obstacle_detected = hit and (self.avoiding or self.block_count >= self.block_confirm)

        if hit:
            self.last_block_time = self.now()

    def emergency_stop(self, x, y, yaw, pts):
        # 라이다 잡음 한 점으로는 비상정지(후진 복구) 안 함
        if len(pts) == 0:
            return False
        forward, lateral = self.to_robot(pts, x, y, yaw)
        inside = ((forward > 0) & (forward < self.front_length + self.emergency_gap)
                  & (np.abs(lateral) < self.half_width))
        return int(np.count_nonzero(inside)) >= self.emergency_min_points

    def can_return(self, x, y, yaw, new):
        if self.obstacle_detected:
            return False

        # 앞쪽 경로 장애물이 회피 시작 거리 안이면 아직 복귀 안 함 (기존: 감속 거리 2.7 m)
        if self.blocked_distance < self.avoid_start_dist:
            return False

        if self.now() - self.last_block_time < self.avoid_hold_time:
            return False

        ahead = self.ahead_path(x, y, 0.0)
        if math.hypot(ahead[0][0] - x, ahead[0][1] - y) > self.return_distance:
            return False

        if len(new):
            forward, _ = self.to_robot(new, x, y, yaw)
            front = new[forward > 0]

            if len(front) and np.min(np.hypot(front[:, 0] - x, front[:, 1] - y)) < self.return_clearance:
                return False

        return True
