# APF Demo Interactive + Dataset Generator 실행 가이드

이 문서는 아래 2개 파일 전용 실행/연동 가이드입니다.

- `launch/apf_demo_real_interactive.py`
- `scripts/dataset_gen_selfcol_apf.py`

기존 `README.md`와 별도로, 실제로 어떤 노드가 뜨고 어떤 토픽을 어디서 받아오는지 중심으로 정리했습니다.

## 1) 사전 준비

```bash
cd ~/ros2_ws
colcon build --packages-select rbpodo_apf_controller rbpodo_bringup ecan_driver
source install/setup.bash
```

실제 로봇 모드 사용 시 로봇 IP 통신 가능 상태여야 합니다.

## 2) `apf_demo_real_interactive.py` 실행 방법

### 실행 커맨드

```bash
python3 $(ros2 pkg prefix rbpodo_apf_controller)/share/rbpodo_apf_controller/launch/apf_demo_real_interactive.py
```

또는 소스 경로에서 직접:

```bash
cd ~/ros2_ws/src/rbpodo_ros2/rbpodo_apf_controller
python3 launch/apf_demo_real_interactive.py
```

### 이 스크립트가 하는 일

이 파일은 직접 ROS 노드를 띄우는 런치 파일이 아니라, 사용자 입력을 받아 아래 런치를 실행하는 인터랙티브 래퍼입니다.

```bash
ros2 launch rbpodo_apf_controller apf_demo_real.launch.py ...
```

## 3) `apf_demo_real.launch.py` 기준 노드/토픽 구조

### 기본 실행 노드

- `apf_controller` (`rbpodo_apf_controller/apf_node.py`)
- `robot_state_publisher`
- `rviz2`

### 조건부 실행 노드

- `joint_state_mapper` (real 모드일 때)
- `rb10_command_bridge` (real 모드일 때)
- `rbpodo_bringup/launch/rbpodo.launch.py` 포함 노드들 (real 모드일 때)
- `fake_tof_publisher` (`use_real_sensor:=false`일 때)
- `fake_proximity_publisher` (`use_real_sensor:=true` + `use_fake_proximity_publisher:=true`일 때)

### 핵심 토픽 흐름

| 토픽 | Publisher | Subscriber | 용도 |
|---|---|---|---|
| `/apf_goal` | 사용자 CLI/RViz, `dataset_gen_selfcol_apf.py` | `apf_controller` | APF 목표점 |
| `/position_controllers/commands` | `apf_controller` | 시뮬레이션 controller, `rb10_command_bridge`(real) | 관절 명령 |
| `/rbpodo/joint_states` | `rb10_command_bridge`(real), bringup stack | `joint_state_mapper`, `apf_controller` | 실기 관절 상태 |
| `/joint_states_mapped` | `joint_state_mapper` | `apf_controller`, `robot_state_publisher` | URDF 관절명(base~wrist3) 상태 |
| `/link3_tof_{N,S,E,W}/range` | `fake_tof_publisher` | `apf_controller` | 가짜 ToF 센서 데이터 |
| `/proximity_distance` | 실센서 드라이버/중간 노드 | `apf_controller` | 통합 proximity 데이터(Float32MultiArray) |
| `/proximity_distance{ID}` | 실센서 드라이버/중간 노드, fake proximity | `apf_controller` | 개별 proximity 데이터(Range) |
| `/apf_debug/markers` | `apf_controller` | RViz | APF 시각화 |
| `/apf_show_repulsive_forces` | `dataset_gen_selfcol_apf.py` | `apf_controller` | 반발력 표시 on/off |
| `/apf_show_attractive_forces` | `dataset_gen_selfcol_apf.py` | `apf_controller` | 인력 표시 on/off |

### APF 제어 서비스

| 서비스 | Server | Client |
|---|---|---|
| `/apf_controller/enable` (`std_srvs/SetBool`) | `apf_controller` | `dataset_gen_selfcol_apf.py` |

## 4) `dataset_gen_selfcol_apf.py` 실행 방법

### 실행 커맨드

```bash
cd ~/ros2_ws/src/rbpodo_ros2/rbpodo_apf_controller/scripts
python3 dataset_gen_selfcol_apf.py
```

### 이 스크립트가 만드는 노드/통신

스크립트 내부에서 ROS2 노드 `sensor_data_collector`를 생성하고 spin 스레드를 돌립니다.

`sensor_data_collector` 구독 토픽:

- `/proximity_distance1` ~ `/proximity_distance8` (`sensor_msgs/Range`)
- `/raw_distance1` ~ `/raw_distance8` (`sensor_msgs/Range`)
- `/tof_distance1` ~ `/tof_distance8` (`sensor_msgs/Range`)

추가로, 같은 노드를 통해 아래 통신도 수행합니다.

- Service client: `/apf_controller/enable`
- Publisher: `/apf_goal`
- Publisher: `/apf_show_repulsive_forces`
- Publisher: `/apf_show_attractive_forces`

로봇 관절값은 ROS 토픽이 아니라 `api.cobot`(RB10 API) 직접 호출로 읽어서 기록합니다.

## 5) 두 스크립트를 함께 사용할 때 권장 순서

1. 터미널 A: APF 런치 실행  
```bash
python3 $(ros2 pkg prefix rbpodo_apf_controller)/share/rbpodo_apf_controller/launch/apf_demo_real_interactive.py
```
2. 터미널 B: 데이터셋 생성 스크립트 실행  
```bash
cd ~/ros2_ws/src/rbpodo_ros2/rbpodo_apf_controller/scripts
python3 dataset_gen_selfcol_apf.py
```
3. 메뉴에서 `6(APF ON)`, `4/5(trajectory 실행)` 등 사용

## 6) 토픽/서비스 점검 명령

```bash
ros2 node list
ros2 topic list
ros2 topic info /apf_goal
ros2 topic info /position_controllers/commands
ros2 topic echo /proximity_distance --once
ros2 service list | grep apf_controller
```

## 7) 주의사항 (중요)

- 현재 워크스페이스의 `rbpodo_proximity_controller`는 소스 `.py`가 없고 `__pycache__`만 존재해서, `fake_proximity_publisher` 내부 구현 토픽은 코드로 직접 검증하지 못했습니다.
- `dataset_gen_selfcol_apf.py`는 `Range` 타입의 `/proximity_distance1~8`, `/raw_distance1~8`, `/tof_distance1~8`를 기대합니다.
- 반면 `ecan_driver` 기본 설정은 `/proximity_distance`, `/raw_distance`, `/tof_distance`의 `Float32MultiArray` 발행입니다.
- 즉, 현재 시스템에서 데이터셋 스크립트를 쓰려면 배열 토픽을 개별 `Range` 토픽으로 분해하는 중간 노드(또는 대응 퍼블리셔) 구성이 필요할 수 있습니다.

