# helper_status

`helper_status`는 odometry를 간단한 `RobotStatus`로 변환해 발행합니다.

## 빌드와 실행

```bash
cd "${AMR_WORKSPACE:-$HOME/workspace/helper_robotics}"
colcon build --symlink-install --packages-select helper_msgs helper_status
source install/setup.bash
ros2 run helper_status status_node
```

## 입력과 출력

| 구분 | topic | 타입 | 사용 필드 |
|---|---|---|---|
| 입력 | `/control/odom` | `nav_msgs/msg/Odometry` | `pose.pose.position.x`, `y` |
| 출력 | `/control/status` | `helper_msgs/msg/RobotStatus` | 전체 status 메시지 |

출력은 10 Hz이며 현재 값은 다음과 같이 채워집니다.

- `robot_id="robot_01"`
- `x`, `y`: 마지막 odometry 위치
- `theta=0.0`: quaternion 변환은 아직 구현되지 않음
- `linear_velocity`, `angular_velocity`: 메시지 기본값 `0.0`
- `battery_percent=80.0`, `current_action="idle"`, `status="normal"`: 고정값

## 구현 로직

오도메트리 콜백이 최신 x, y 좌표를 저장합니다. 타이머는 이 좌표로 `RobotStatus`를 구성해 발행합니다.
인터페이스 연결 시험용으로 배터리와 동작 상태에는 고정값을 사용합니다.

```bash
ros2 topic echo /control/status
```
