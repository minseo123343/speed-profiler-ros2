# Speed Profiler — 곡률 기반 속도 프로파일러 (ROS2 / F1TENTH)

레이스라인의 **곡률**과 차량의 **가감속 한계**를 반영해 경로의 모든 지점에서 낼 수 있는 최적 속도를 계산하고,
Pure Pursuit 조향과 결합해 주행 명령을 내보내는 ROS2 패키지입니다.

- **기간**: (2025.09.01 ~ 2025.12.01)
- **팀 구성**: 3인 (이 저장소는 그중 본인이 담당한 패키지입니다)
- **사용 기술**: ROS2 Humble · C++(rclcpp) · Python(rclpy) · F1TENTH Gym
- **결과**: 자율주행 대회 주행에서 코너 진입 시 차량 흔들림 완화

---

## 문제

레이스라인을 따라 달릴 때 구간마다 적절한 속도를 정하기 어려웠고, 코너에 빠른 속도로 들어가면
경로 추종 제어기가 큰 조향을 급하게 넣으면서 차량이 좌우로 흔들렸습니다.

## 전체 구조

```
Global Path Publisher ──/global_path──────────┐
        (팀원)                                 ▼
Curvature Estimator ──/curvature_profile──▶ Speed Profiler (C++) ──/target_speed──▶ Speed to Drive (Python) ──/drive──▶ 차량
        (팀원)                                 ▲                                      (Pure Pursuit, 50Hz)
                         /car_state/pose_GT ───┘
```

| 노드 | 언어 | 역할 |
| --- | --- | --- |
| `speed_profiler_node` | C++ | 경로와 곡률로 지점별 목표 속도 계산, 현재 위치의 목표 속도 발행 |
| `speed_to_drive_node.py` | Python | 목표 속도 + Pure Pursuit 조향각으로 주행 명령 발행 |
| `odom_to_pose_node.py` | Python | 시뮬레이터 Odometry를 PoseStamped로 변환 |

> 기준 경로 발행(Global Path Publisher)과 곡률 추정(Curvature Estimator) 노드는 팀원이 담당해 이 저장소에 포함되어 있지 않습니다.

## 핵심 알고리즘

### 1. 곡률 기반 최대 속도
횡가속도 한계 안에서 낼 수 있는 최대 속도를 각 지점마다 계산합니다.

$$v_\kappa = \min\left(\sqrt{\frac{a_{lat,max}}{|\kappa| + \epsilon}},\ v_{max}\right)$$

### 2. 전방 패스 (가속 제한)
경로를 앞에서 뒤로 훑으며, 이전 지점 속도에서 최대 가속도로 낼 수 있는 속도를 넘지 않도록 제한합니다.

$$v_i = \min\left(v_{\kappa,i},\ \sqrt{v_{i-1}^2 + 2\,a_{accel}\,\Delta s}\right)$$

### 3. 후방 패스 (감속 제한)
경로를 뒤에서 앞으로 훑으며 최대 감속도를 반영합니다. 이 단계 덕분에 **코너 앞에서 미리 감속**합니다.

$$v_i = \min\left(v_i,\ \sqrt{v_{i+1}^2 + 2\,a_{decel}\,\Delta s}\right)$$

### 4. Pure Pursuit 조향
1.5m 앞의 경로 지점을 목표로 조향각을 계산하고(휠베이스 0.33m), 최대 조향각 0.4rad로 제한합니다.

## 토픽

| 방향 | 토픽 | 타입 |
| --- | --- | --- |
| 구독 | `/global_path` | `nav_msgs/Path` (Transient Local) |
| 구독 | `/curvature_profile` | `std_msgs/Float64MultiArray` (Transient Local) |
| 구독 | `/sector_boundaries` | `std_msgs/Int32MultiArray` (현재는 저장만) |
| 구독 | `/car_state/pose_GT` | `geometry_msgs/PoseStamped` |
| 발행 | `/target_speed_profile` | `std_msgs/Float64MultiArray` |
| 발행 | `/target_speed` | `std_msgs/Float64` |
| 발행 | `/drive` | `ackermann_msgs/AckermannDriveStamped` |

## 파라미터

| 이름 | 기본값 | 런치 파일 값 | 설명 |
| --- | --- | --- | --- |
| `a_lat_max` | 6.0 | 3.0 | 최대 횡가속도 [m/s²] |
| `a_lon_accel_max` | 3.0 | 3.0 | 최대 가속도 [m/s²] |
| `a_lon_decel_max` | 5.0 | 5.0 | 최대 감속도 [m/s²] |
| `v_max` | 12.0 | 5.0 | 최고 속도 [m/s] |
| `epsilon_kappa` | 1e-6 | 1e-6 | 곡률 0 나눗셈 방지 |

## 실행

```bash
cd ~/ros2_ws/src
git clone (이 저장소 주소)
cd ~/ros2_ws
colcon build --packages-select speed_profiler
source install/setup.bash

ros2 launch speed_profiler speed_profiler.launch.py
ros2 run speed_profiler speed_to_drive_node.py
```

`/global_path`와 `/curvature_profile`을 발행하는 노드와 F1TENTH 시뮬레이터가 함께 실행되어 있어야 합니다.

## 참고 자료

- 국민대학교 mpc 논문
- [PythonRobotics](https://github.com/AtsushiSakai/PythonRobotics)
- [F1TENTH Gym](https://github.com/f1tenth/f1tenth_gym)
