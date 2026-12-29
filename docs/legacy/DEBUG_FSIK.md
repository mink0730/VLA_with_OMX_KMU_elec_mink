# fsik.py 디버깅 가이드

## 문제: velocities가 0으로 발행됨

### 원인 분석
1. **오차벡터가 지속적으로 수신되지 않음**
   - `--once` 옵션으로 한 번만 발행하면 500ms 후 타임아웃
   - 타임아웃 후 `publish_stop_command()` 호출 → velocities = 0

2. **오차벡터가 0이거나 매우 작음**
   - 카르테시안 속도가 거의 0이면 정지 명령 발행

3. **Jacobian 계산 실패**
   - 조인트 상태가 업데이트되지 않음
   - 계산 오류 발생

## 해결 방법

### 1. 오차벡터를 지속적으로 발행 (중요!)

```bash
# ❌ 잘못된 방법 (한 번만 발행)
ros2 topic pub --once /error_vector geometry_msgs/msg/TwistStamped "..."

# ✅ 올바른 방법 (지속적으로 발행)
ros2 topic pub -r 10 /error_vector geometry_msgs/msg/TwistStamped "
{
  header: {frame_id: 'world', stamp: {sec: 0, nanosec: 0}},
  twist: {
    linear: {x: 0.05, y: 0.0, z: 0.0},
    angular: {x: 0.0, y: 0.0, z: 0.0}
  }
}"
```

### 2. 디버깅 모드로 실행

```bash
# 디버그 로그 활성화
ros2 run vla_bridge_pkg fsik --ros-args --log-level debug
```

**확인할 로그:**
- `오차벡터 수신: ...` - 오차벡터가 수신되고 있는지
- `조인트 속도 계산: ...` - 계산된 속도 값
- `조인트 속도 발행: ...` - 실제 발행되는 속도

### 3. 함께 실행해야 하는 것

#### 필수:
1. **robot_state_publisher** (조인트 상태 발행)
   ```bash
   # 일반적으로 launch 파일에서 자동 실행됨
   ros2 launch open_manipulator_x_bringup hardware.launch.py
   ```

2. **로봇 하드웨어 또는 시뮬레이션**
   - 실제 로봇이 실행 중이거나
   - Gazebo 시뮬레이션이 실행 중이어야 함

#### 확인 명령어:
```bash
# 조인트 상태가 발행되고 있는지 확인
ros2 topic echo /joint_states --once

# robot_state_publisher가 실행 중인지 확인
ros2 node list | grep robot_state_publisher
```

## 점검 체크리스트

### ✅ 1단계: 기본 확인
```bash
# 터미널 1: 노드 실행 (디버그 모드)
cd ~/colcon_ws
source install/setup.bash
ros2 run vla_bridge_pkg fsik --ros-args --log-level debug
```

**확인 사항:**
- `[INFO] Fast IK Node initialized` 메시지 출력
- 에러 메시지 없음

### ✅ 2단계: 조인트 상태 확인
```bash
# 터미널 2: 조인트 상태 확인
ros2 topic echo /joint_states --once
```

**확인 사항:**
- `joint1`, `joint2`, `joint3`, `joint4`가 포함되어 있음
- `position` 값이 유효함 (NaN이 아님)

### ✅ 3단계: 오차벡터 지속 발행
```bash
# 터미널 3: 오차벡터 지속 발행 (10Hz)
ros2 topic pub -r 10 /error_vector geometry_msgs/msg/TwistStamped "
{
  header: {frame_id: 'world', stamp: {sec: 0, nanosec: 0}},
  twist: {
    linear: {x: 0.05, y: 0.0, z: 0.0},
    angular: {x: 0.0, y: 0.0, z: 0.0}
  }
}"
```

**확인 사항:**
- 터미널 1에서 `오차벡터 수신: ...` 로그가 계속 출력됨
- `조인트 속도 계산: ...` 로그가 출력됨
- `조인트 속도 발행: ...` 로그가 출력됨

### ✅ 4단계: 조인트 궤적 확인
```bash
# 터미널 4: 조인트 궤적 모니터링
ros2 topic echo /arm_controller/joint_trajectory --field points[0].velocities
```

**확인 사항:**
- `velocities` 값이 0이 아님
- 값이 지속적으로 업데이트됨

## 문제별 해결 방법

### 문제 1: "오차벡터 수신" 로그가 없음
**원인:** `/error_vector` 토픽이 발행되지 않음

**해결:**
```bash
# 오차벡터를 지속적으로 발행
ros2 topic pub -r 10 /error_vector geometry_msgs/msg/TwistStamped "..."
```

### 문제 2: "조인트 속도 계산 실패" 로그
**원인:** Jacobian 계산 오류 또는 조인트 상태 미수신

**해결:**
```bash
# 조인트 상태 확인
ros2 topic echo /joint_states

# robot_state_publisher 실행 확인
ros2 node list
```

### 문제 3: 계산된 속도가 0
**원인:** 
- 오차벡터가 0에 가까움
- Jacobian이 특이점 근처

**해결:**
```bash
# 더 큰 오차벡터 값 사용
ros2 topic pub -r 10 /error_vector geometry_msgs/msg/TwistStamped "
{
  header: {frame_id: 'world', stamp: {sec: 0, nanosec: 0}},
  twist: {
    linear: {x: 0.1, y: 0.0, z: 0.0},  # 0.05 → 0.1로 증가
    angular: {x: 0.0, y: 0.0, z: 0.0}
  }
}"
```

### 문제 4: velocities가 간헐적으로만 나타남
**원인:** 오차벡터가 간헐적으로만 수신됨

**해결:**
- `-r 10` 이상으로 지속 발행
- 또는 외부 노드에서 지속적으로 발행하도록 수정

## 완전한 테스트 시나리오

```bash
# 터미널 1: 로봇 실행 (또는 시뮬레이션)
ros2 launch open_manipulator_x_bringup hardware.launch.py

# 터미널 2: fsik 노드 실행 (디버그 모드)
cd ~/colcon_ws && source install/setup.bash
ros2 run vla_bridge_pkg fsik --ros-args --log-level debug

# 터미널 3: 오차벡터 지속 발행 (10Hz)
ros2 topic pub -r 10 /error_vector geometry_msgs/msg/TwistStamped "
{
  header: {frame_id: 'world', stamp: {sec: 0, nanosec: 0}},
  twist: {
    linear: {x: 0.05, y: 0.0, z: 0.0},
    angular: {x: 0.0, y: 0.0, z: 0.0}
  }
}"

# 터미널 4: 조인트 궤적 확인
ros2 topic echo /arm_controller/joint_trajectory --field points[0].velocities
```

## 예상 출력

### 정상 동작 시:
```
# 터미널 2 (fsik 노드):
[DEBUG] [fast_ik_node]: 오차벡터 수신: linear=(0.0500, 0.0000, 0.0000), angular=(0.0000, 0.0000, 0.0000)
[DEBUG] [fast_ik_node]: 조인트 속도 계산: [0.1234, -0.0567, 0.0234, 0.0123], ...
[INFO] [fast_ik_node]: 조인트 속도 발행: ['0.1234', '-0.0567', '0.0234', '0.0123'], ...

# 터미널 4 (조인트 궤적):
points:
- velocities:
  - 0.1234
  - -0.0567
  - 0.0234
  - 0.0123
```

### 문제 발생 시:
```
# velocities가 0인 경우:
points:
- velocities:
  - 0.0
  - 0.0
  - 0.0
  - 0.0
```

이 경우 터미널 2의 로그를 확인하여 원인 파악

