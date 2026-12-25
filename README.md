<h1 align="center">Helper Robotics AMR</h1>
<p align="center"><strong>ROS 2 Humble · Nav2 · VDA5050 · Ubuntu 22.04</strong></p>

실내 이동 로봇이 목적지를 받으면 LiDAR와 깊이 카메라로 주변을 살피고, Nav2가 계산한 속도를 좌우 모터 명령으로 변환합니다. 장비 없이 가상 센서로 주행을 확인하거나 MQTT 관제 패널에서 주문을 보낼 수 있습니다.

![LiDAR와 깊이 카메라의 처리 결과가 위치 추정과 속도 제한에 쓰이고, Nav2가 주행을 계획하며 MQTT 어댑터가 주문과 상태를 주고받습니다.](docs/figures/overview.svg)

[가상 주행 영상](#가상-주행) · [설치와 빌드](#설치와-빌드) · [관제 연동](#관제-연동)

## 어디서 시작할까요?

먼저 [설치와 빌드](#설치와-빌드)를 마친 뒤 목적에 맞는 실행 방법을 선택하세요.

| 해 보고 싶은 일 | 준비물 | 실행 방법 |
|---|---|---|
| RViz에서 목표를 찍고 정지·재개하기 | ROS 2와 RViz | [가상 주행](#가상-주행) |
| 브라우저에서 주문을 보내고 로봇 상태 확인하기 | 가상 주행 환경과 MQTT 브로커 | [관제 연동](#관제-연동) |
| 현장 지도를 만들고 저장한 지도로 주행하기 | 실제 센서, 구동부, USB 포트 설정 | [실제 로봇](#실제-로봇) |

**구현 범위** — VDA5050 어댑터는 데모에 필요한 주문, 즉시 동작, 상태 메시지를 처리합니다. MD200T 드라이버의 오도메트리는 명령 RPM을 적분해 추정하므로 바퀴가 미끄러지면 실제 위치와 차이가 생길 수 있습니다.

## 패키지별 역할

| 패키지 | 역할 |
|---|---|
| [helper_perception](src/helper_perception/README.md) | 전·후방 LiDAR와 깊이 영상 처리, 장애물 판단 |
| [helper_navigation](src/helper_navigation/README.md) | SLAM, 위치 추정, Nav2 경로 계획과 정지·재개 |
| [helper_control](src/helper_control/README.md) | 속도 명령 제한, 차동 구동 RPM 변환, MD200T 통신 |
| [helper_vda5050](src/helper_vda5050/README.md) | MQTT 주문과 ROS 2 주행 명령 변환, 상태 발행 |
| [helper_description](src/helper_description/README.md) | 로봇 URDF와 센서 좌표계 |
| [helper_status](src/helper_status/README.md) · [helper_msgs](src/helper_msgs/README.md) | 로봇 상태 발행과 사용자 정의 메시지 |
| [helper_cmd_vel_test](src/helper_test/helper_cmd_vel_test/README.md) | 모터와 속도 제한 로직에 사용할 테스트 명령 발행 |

## 설치와 빌드

Ubuntu 22.04, ROS 2 Humble Desktop, Python 3.10을 기준으로 합니다. `rosdep init`은 PC마다 최초 한 번만 실행합니다.

```bash
sudo apt update
sudo apt install -y \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-vcstool

sudo rosdep init
rosdep update
```

저장소를 복제하고 [dependencies.repos](dependencies.repos)에 지정된 LiDAR 드라이버를 가져옵니다.

```bash
mkdir -p ~/workspace
cd ~/workspace
git clone https://github.com/yr99032536-hue/hprobotics_amr2.git helper_robotics
cd helper_robotics
export AMR_WORKSPACE="$PWD"
vcs import src < dependencies.repos
```

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y
colcon build --symlink-install
source install/setup.bash
```

새 터미널을 열 때마다 아래 설정을 불러오세요. 다른 경로에 복제했다면 `AMR_WORKSPACE`를 해당 폴더의 절대 경로로 지정합니다.

```bash
source /opt/ros/humble/setup.bash
export AMR_WORKSPACE="${AMR_WORKSPACE:-$HOME/workspace/helper_robotics}"
source "$AMR_WORKSPACE/install/setup.bash"
```

## 가상 주행

아래 데모는 가상 센서와 속도 명령으로 계산한 위치를 사용합니다. `stop` 명령을 보내면 속도가 0으로 떨어지고, 3초 뒤 `run`을 보내면 같은 목표를 향해 다시 움직입니다.

[![가상 AMR이 3초 동안 멈췄다가 같은 목표로 다시 출발하는 주행 기록](docs/media/nav2-stop-resume.webp)](https://www.youtube.com/watch?v=8-BmFYStZ_0)

**[YouTube에서 보기 · 18초](https://www.youtube.com/watch?v=8-BmFYStZ_0)** · [MP4 내려받기](https://github.com/yr99032536-hue/hprobotics_amr2/raw/refs/heads/main/docs/media/nav2-stop-resume.mp4)

파란 선은 Nav2가 처음 계획한 경로이고, 민트색 선은 `/control/odom`에 기록된 가상 주행 경로입니다. 목표까지 0.24 m가 남았을 때 위치 허용 오차 0.25 m 안에 들어와 Nav2가 도착을 보고했습니다. 실물 모터나 물리 시뮬레이터 없이 다음 명령으로 실행할 수 있습니다.

```bash
ros2 launch helper_navigation behavior_nav2_demo.launch.py rviz:=true
```

RViz에서 **2D Goal Pose**로 목적지를 지정하세요. 별도 터미널에서 다음 두 명령을 하나씩 실행해 정지와 재개를 확인합니다.

```bash
ros2 topic pub --times 3 /planning/behavior_cmd \
  std_msgs/msg/String "{data: stop}"

ros2 topic pub --times 3 /planning/behavior_cmd \
  std_msgs/msg/String "{data: run}"
```

## 관제 연동

로컬 MQTT 브로커를 준비합니다.

```bash
sudo apt install -y mosquitto mosquitto-clients
sudo systemctl enable --now mosquitto
```

세 터미널에서 다음 명령을 각각 실행합니다. 가상 주행이 이미 실행 중이면 두 번째 명령부터 시작합니다.

**1. 가상 주행**

```bash
ros2 launch helper_navigation behavior_nav2_demo.launch.py rviz:=true
```

**2. VDA5050 어댑터**

```bash
ros2 launch helper_vda5050 vda5050_adapter.launch.py \
  broker_host:=localhost
```

**3. 브라우저 제어 패널**

```bash
ros2 launch helper_vda5050 vda5050_demo_panel.launch.py \
  broker_host:=localhost
```

[로컬 관제 패널](http://127.0.0.1:8088)에서 주행 주문과 즉시 동작을 전송합니다.

## 실제 로봇

> [!WARNING]
> 구동 바퀴를 지면에서 띄운 상태로 먼저 시험하고 비상 정지 수단을 확보하세요. 아래 `motor:=true` 명령은 실제 구동부를 활성화합니다.

### USB 포트 확인

```bash
cd "$AMR_WORKSPACE"
./scripts/usb_port_setup.sh scan
./scripts/usb_port_setup.sh configure
source config/usb_ports.env
./scripts/usb_port_setup.sh check
```

독립 모터 실행 스크립트는 현재 스크립트 위치 또는 `AMR_WORKSPACE`를 기준으로 설치 폴더를 찾습니다. `AMR_MOTOR_DRIVER_PORT`가 비어 있으면 중단합니다. 설정된 장치가 실제 모터 드라이버와 일치하는지 확인하세요.

시리얼 접근 권한이 없으면 다음 명령을 실행한 뒤 로그아웃하고 다시 로그인합니다.

```bash
sudo usermod -aG dialout "$USER"
```

### 지도 생성과 저장

먼저 모터 출력을 끈 상태에서 LiDAR와 SLAM을 확인합니다.

```bash
ros2 launch helper_navigation slam_bringup.launch.py \
  motor:=false \
  rviz:=true
```

확인을 마치고 앞의 실행을 종료한 뒤 모터를 활성화합니다.

```bash
ros2 launch helper_navigation slam_bringup.launch.py \
  motor:=true \
  rviz:=true
```

별도 터미널에서 지도를 저장합니다.

```bash
ros2 run nav2_map_server map_saver_cli -f \
  "$AMR_WORKSPACE/src/helper_navigation/maps/helper_map"
```

### 저장한 지도로 주행

앞에서 저장한 `helper_map.yaml`을 사용합니다. 다른 이름으로 저장했다면 `map` 인자를 변경하세요.

```bash
source "$AMR_WORKSPACE/config/usb_ports.env"

ros2 launch helper_navigation map_navigation.launch.py \
  map:="$AMR_WORKSPACE/src/helper_navigation/maps/helper_map.yaml" \
  front_lidar_port:=${AMR_FRONT_LIDAR_PORT} \
  motor_port:=${AMR_MOTOR_DRIVER_PORT} \
  motor:=true \
  rviz:=true
```

RViz의 **2D Pose Estimate**로 초기 위치를 지정한 다음 **2D Goal Pose**로 목적지를 지정합니다. 깊이 카메라 장애물 인식과 자동 정지·재개 기능은 각각 별도 터미널에서 실행합니다.

```bash
ros2 launch helper_perception depth_obstacle.launch.py
```

```bash
ros2 launch helper_perception perception_behavior_gate.launch.py
```
