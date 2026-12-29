# fsik.py 테스트 가이드

## 1. 빌드 및 환경 설정

```bash
# 워크스페이스로 이동
cd ~/colcon_ws

# 패키지 빌드
colcon build --packages-select vla_bridge_pkg

# 환경 설정
source install/setup.bash
```

## 2. 노드 실행

### 터미널 1: fsik 노드 실행
```bash
cd ~/colcon_ws
source install/setup.bash
ros2 run vla_bridge_pkg fsik
```

**정상 실행 시 출력:**
```
[INFO] [fast_ik_node]: Fast IK Node initialized. Publishing /arm_controller/joint_trajectory
[INFO] [fast_ik_node]: Using SR Jacobian algorithm (exact implementation)
```

## 3. 토픽 확인

### 터미널 2: 토픽 목록 확인
```bash
ros2 topic list | grep -E "(error_vector|joint_states|joint_trajectory|gripper)"
```

**예상 출력:**
```
/arm_controller/joint_trajectory
/error_vector
/gripper_cmd
/joint_states
```

### 토픽 정보 확인
```bash
# 오차벡터 토픽 확인
ros2 topic info /error_vector

# 조인트 궤적 토픽 확인
ros2 topic info /arm_controller/joint_trajectory

# 조인트 상태 토픽 확인
ros2 topic info /joint_states
```

## 4. 조인트 상태 확인

### 터미널 3: 조인트 상태 모니터링
```bash
ros2 topic echo /joint_states
```

**확인 사항:**
- `joint1`, `joint2`, `joint3`, `joint4`가 포함되어 있는지
- `position` 값이 정상적으로 업데이트되는지

## 5. 오차벡터 발행 테스트

### 테스트 1: X 방향 이동 (0.05 m/s)
```bash
ros2 topic pub --once /error_vector geometry_msgs/msg/TwistStamped "
{
  header: {frame_id: 'world', stamp: {sec: 0, nanosec: 0}},
  twist: {
    linear: {x: 0.05, y: 0.0, z: 0.0},
    angular: {x: 0.0, y: 0.0, z: 0.0}
  }
}"
```

### 테스트 2: Y 방향 이동 (0.03 m/s)
```bash
ros2 topic pub --once /error_vector geometry_msgs/msg/TwistStamped "
{
  header: {frame_id: 'world', stamp: {sec: 0, nanosec: 0}},
  twist: {
    linear: {x: 0.0, y: 0.03, z: 0.0},
    angular: {x: 0.0, y: 0.0, z: 0.0}
  }
}"
```

### 테스트 3: Z 방향 이동 (0.02 m/s)
```bash
ros2 topic pub /error_vector geometry_msgs/msg/TwistStamped "
{
  header: {frame_id: 'world', stamp: {sec: 0, nanosec: 0}},
  twist: {
    linear: {x: 0.0, y: 0.0, z: 0.02},
    angular: {x: 0.0, y: 0.0, z: 0.0}
  }
}"
```

### 테스트 4: 지속 발행 (1Hz)
```bash
ros2 topic pub -r 1 /error_vector geometry_msgs/msg/TwistStamped "
{
  header: {frame_id: 'world', stamp: {sec: 0, nanosec: 0}},
  twist: {
    linear: {x: 0.05, y: 0.0, z: 0.0},
    angular: {x: 0.0, y: 0.0, z: 0.0}
  }
}"
```

## 6. 조인트 궤적 확인

### 터미널 4: 조인트 궤적 모니터링
```bash
ros2 topic echo /arm_controller/joint_trajectory
```

**확인 사항:**
- `joint_names`: ["joint1", "joint2", "joint3", "joint4"]
- `points[0].positions`: 조인트 목표 위치 (rad)
- `points[0].velocities`: 조인트 속도 (rad/s)
- 메시지가 100Hz로 발행되는지 (약 10ms마다)

## 7. 실시간 모니터링 (통합)

### 모든 토픽 동시 모니터링
```bash
# 터미널 1: 오차벡터
ros2 topic echo /error_vector

# 터미널 2: 조인트 상태
ros2 topic echo /joint_states --field name,position

# 터미널 3: 조인트 궤적
ros2 topic echo /arm_controller/joint_trajectory --field joint_names,points
```

## 8. 토픽 발행 속도 확인

```bash
# 오차벡터 발행 속도
ros2 topic hz /error_vector

# 조인트 궤적 발행 속도 (100Hz여야 함)
ros2 topic hz /arm_controller/joint_trajectory
```

## 9. 노드 상태 확인

```bash
# 노드 목록 확인
ros2 node list

# fast_ik_node 정보 확인
ros2 node info /fast_ik_node
```

## 10. 에러 확인

### 로그 레벨 변경 (더 자세한 로그)
```bash
# 노드 실행 시 로그 레벨 설정
ros2 run vla_bridge_pkg fsik --ros-args --log-level debug
```

### 일반적인 문제 해결

1. **조인트 상태 미수신**
   ```bash
   # joint_states 토픽 확인
   ros2 topic echo /joint_states
   ```
   - 로봇이 실행 중이어야 함
   - robot_state_publisher가 실행 중이어야 함

2. **조인트 궤적 미발행**
   - 오차벡터가 수신되고 있는지 확인
   - 조인트 상태가 수신되고 있는지 확인
   - 노드 로그에서 에러 메시지 확인

3. **Jacobian 계산 실패**
   - 조인트 각도가 유효한 범위 내인지 확인
   - 노드 로그에서 "Jacobian 계산 오류" 메시지 확인

## 11. 간단한 통합 테스트 스크립트

```bash
#!/bin/bash
# test_fsik.sh

echo "=== fsik.py 테스트 ==="

# 1. 빌드 확인
echo "1. 빌드 확인..."
cd ~/colcon_ws
colcon build --packages-select vla_bridge_pkg
source install/setup.bash

# 2. 토픽 확인
echo "2. 토픽 확인..."
ros2 topic list | grep -E "(error_vector|joint_states|joint_trajectory)"

# 3. 노드 실행 (백그라운드)
echo "3. 노드 실행..."
ros2 run vla_bridge_pkg fsik &
FSIK_PID=$!

sleep 2

# 4. 테스트 명령 발행
echo "4. 테스트 명령 발행..."
ros2 topic pub --once /error_vector geometry_msgs/msg/TwistStamped "
{
  header: {frame_id: 'world', stamp: {sec: 0, nanosec: 0}},
  twist: {
    linear: {x: 0.05, y: 0.0, z: 0.0},
    angular: {x: 0.0, y: 0.0, z: 0.0}
  }
}"

sleep 1

# 5. 조인트 궤적 확인
echo "5. 조인트 궤적 확인..."
timeout 2 ros2 topic echo /arm_controller/joint_trajectory --once

# 6. 정리
echo "6. 정리..."
kill $FSIK_PID 2>/dev/null

echo "=== 테스트 완료 ==="
```

## 12. 성능 확인

```bash
# CPU 사용률 확인
top -p $(pgrep -f "ros2 run vla_bridge_pkg fsik")

# 메모리 사용량 확인
ps aux | grep "fsik"
```

## 13. 실제 로봇과 연동 테스트

1. **로봇 실행**
   ```bash
   ros2 launch open_manipulator_x_bringup hardware.launch.py
   ```

2. **fsik 노드 실행** (다른 터미널)
   ```bash
   ros2 run vla_bridge_pkg fsik
   ```

3. **오차벡터 발행**
   ```bash
   ros2 topic pub -r 10 /error_vector geometry_msgs/msg/TwistStamped "
   {
     header: {frame_id: 'world', stamp: {sec: 0, nanosec: 0}},
     twist: {
       linear: {x: 0.02, y: 0.0, z: 0.0},
       angular: {x: 0.0, y: 0.0, z: 0.0}
     }
   }"
   ```

4. **로봇 움직임 확인**
   - 로봇이 X 방향으로 부드럽게 이동해야 함
   - 조인트가 자연스럽게 움직여야 함

