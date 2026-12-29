#!/usr/bin/env python3
"""
Action Chunk Publisher Node - JSON 파일에서 joint/action chunk (Nx5)를 읽어서 순차적으로 토픽 발행

[기능]
-------
이 노드는 latest_action_chunk.json 파일을 주기적으로 읽어서:
1. joint/action chunk (예: 7 steps x 5 dimensions)의 각 step을 **첫 번째 행부터 마지막 행까지 순차적으로 발행**
2. 각 step마다:
   - 인덱스 0~3을 **절대 조인트 위치(pos)** 로 해석하여,
     `/joint_position_cmd` 토픽으로 JointTrajectory 메시지 발행 (joint1~joint4)
   - 인덱스 4를 /gripper_cmd 토픽으로 GripperCommand 메시지 발행 (그리퍼 위치 스칼라)

[데이터 흐름]
-------------
latest_action_chunk.json 파일 (예: 7x5 형태)
    ↓
joint_chunk_pub_node (JSON 파싱 및 순차적 발행)
    ↓
    Step 0: ─→ /joint_position_cmd, /gripper_cmd
    Step 1: ─→ /joint_position_cmd, /gripper_cmd
    ...
    Step 6: ─→ /joint_position_cmd, /gripper_cmd

[사용 예시]
-----------
# 노드 실행
ros2 run vla_bridge_pkg joint_chunk_pub_node_pos

# JSON 파일 경로 지정
ros2 run vla_bridge_pkg joint_chunk_pub_node_pos --ros-args -p json_file_path:=/path/to/joint_chunk.json

# Step 발행 간격 조정 (기본값: 0.1초)
ros2 run vla_bridge_pkg joint_chunk_pub_node_pos --ros-args -p step_interval:=0.05
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from control_msgs.msg import GripperCommand
from std_msgs.msg import Header
from builtin_interfaces.msg import Duration as DurationMsg
from sensor_msgs.msg import JointState
import json
import os


# 기본 설정
DEFAULT_JSON_PATH = os.path.join(
    os.path.expanduser(os.environ.get("VLA_RUNTIME_DIR", "~/vla_runtime")),
    "received_action_chunks", "latest_action_chunk.json")
DEFAULT_READ_PERIOD = 1  # JSON 파일 읽기 주기 [s] (step_interval과 동일하게 설정)
DEFAULT_STEP_INTERVAL = 1.1  # 각 step 발행 간격 [s] (100Hz)
DEFAULT_GRIPPER_MAX_EFFORT = 10.0  # 그리퍼 최대 힘 [N]
DEFAULT_MAX_STEPS = 0  # 발행할 최대 step 개수 (0 이하이면 모든 step 발행)
BASE_FRAME_ID = "world"  # MoveIt Servo 설정과 동일
GRIPPER_POSITION_MIN = -0.005  # 최소값 [m]
GRIPPER_POSITION_MAX = 0.0183  # 최대값 [m]

class JointChunkPublisherNode(Node):
    """JSON 파일에서 joint_chunk (5x5)를 읽어서 순차적으로 토픽 발행하는 노드"""

    def __init__(self):
        super().__init__('joint_chunk_pub_node')
        qos_profile = QoSProfile(depth=10)

        # 파라미터 선언
        self.declare_parameter('json_file_path', DEFAULT_JSON_PATH)
        self.declare_parameter('read_period', DEFAULT_READ_PERIOD)
        self.declare_parameter('step_interval', DEFAULT_STEP_INTERVAL)
        self.declare_parameter('gripper_max_effort', DEFAULT_GRIPPER_MAX_EFFORT)
        self.declare_parameter('max_steps', DEFAULT_MAX_STEPS)

        # 파라미터 가져오기
        json_file_path_param = self.get_parameter('json_file_path').get_parameter_value().string_value
        # 빈 문자열이면 기본값 사용
        self.json_file_path = json_file_path_param if json_file_path_param else DEFAULT_JSON_PATH
        self.read_period = self.get_parameter('read_period').get_parameter_value().double_value
        self.step_interval = self.get_parameter('step_interval').get_parameter_value().double_value
        self.gripper_max_effort = self.get_parameter('gripper_max_effort').get_parameter_value().double_value
        max_steps_param = self.get_parameter('max_steps').get_parameter_value().integer_value
        # 0 이하이면 None (모든 step 발행), 그 외에는 해당 개수만큼만 발행
        self.max_steps = None if max_steps_param <= 0 else max_steps_param

        # Publisher 생성
        self.joint_position_cmd_publisher = self.create_publisher(
            JointTrajectory, "/joint_position_cmd", qos_profile
        )
        self.gripper_cmd_publisher = self.create_publisher(
            GripperCommand, "/gripper_cmd", qos_profile
        )

        # 상태 변수
        self.last_timestamp = None  # 마지막으로 읽은 타임스탬프 (중복 발행 방지)
        self.current_joint_chunk = None  # 현재 처리 중인 joint_chunk
        self.current_step_index = 0  # 현재 발행할 step 인덱스
        self.last_step_publish_time = None  # 마지막 step 발행 시간

        # 타이머 생성 (주기적으로 JSON 파일 읽기 및 step 발행)
        self.timer = self.create_timer(self.read_period, self.timer_callback)

        self.get_logger().info(f"Joint Chunk Publisher Node initialized")
        self.get_logger().info(f"JSON file path: {self.json_file_path}")
        self.get_logger().info(f"Read period: {self.read_period} s")
        self.get_logger().info(f"Step interval: {self.step_interval} s")
        self.get_logger().info(f"Max steps to publish: {self.max_steps if self.max_steps else 'all'}")
        self.get_logger().info(f"Publishing to /joint_position_cmd and /gripper_cmd")

    def timer_callback(self):
        """타이머 콜백: JSON 파일 읽기 및 순차적 step 발행"""
        # 1. 현재 joint_chunk가 없을 때만 새 chunk 확인 (발행 중에는 새 chunk 로드 안 함)
        if self.current_joint_chunk is None:
            self.check_and_load_new_chunk()
            # chunk를 읽었으면 다음 호출에서 발행됨 (last_step_publish_time이 None이므로)
            return
        
        # 2. 현재 joint_chunk가 있고, 다음 step을 발행할 시간이 되었으면 발행
        current_time = self.get_clock().now().nanoseconds / 1e9
        
        # 첫 번째 step이거나, step_interval 시간이 지났으면 발행
        if (self.last_step_publish_time is None or 
            current_time - self.last_step_publish_time >= self.step_interval):
            self.publish_current_step()
            self.last_step_publish_time = current_time

    def check_and_load_new_chunk(self):
        """JSON 파일을 읽어서 새로운 joint_chunk가 있는지 확인"""
        try:
            # JSON 파일 존재 확인
            if not os.path.exists(self.json_file_path):
                self.get_logger().debug(f"JSON file not found: {self.json_file_path}")
                return

            # JSON 파일 읽기
            with open(self.json_file_path, 'r') as f:
                data = json.load(f)

            # 타입/키 확인
            # - 기존에는 type == 'joint' 그리고 data['joint']만 사용했지만,
            #   현재 latest_action_chunk.json 은 type == 'action', key == 'action' 형식이므로
            #   두 경우 모두 지원하도록 처리.
            chunk_type = data.get('type')
            joint_chunk = None

            if 'joint' in data and isinstance(data['joint'], list):
                # type 필드는 'joint' 이거나, 없더라도 joint 키가 있으면 joint로 간주
                if chunk_type not in (None, 'joint'):
                    self.get_logger().debug(f"joint key found but type={chunk_type}, 계속 진행")
                joint_chunk = data['joint']
            elif 'action' in data and isinstance(data['action'], list):
                # latest_action_chunk.json (type='action', key='action') 지원
                joint_chunk = data['action']
            else:
                self.get_logger().warn("Invalid joint/action format in JSON (joint/action key 없음)")
                return

            # joint_chunk가 배열의 배열인지 확인 (5 steps x 5 dims)
            if not isinstance(joint_chunk[0], list):
                # 단일 joint인 경우 (5차원) → 1x5로 변환
                if len(joint_chunk) == 5:
                    joint_chunk = [joint_chunk]
                else:
                    self.get_logger().warn(
                        f"Invalid joint_chunk format: expected 5x5 or 1x5, got {len(joint_chunk)}"
                    )
                    return

            # 타임스탬프 확인 (새로운 chunk인지 확인)
            current_timestamp = data.get('timestamp')
            # JSON 파일(또는 timestamp)이 변경되지 않았다면, 이번 주기에는 발행하지 않음
            if current_timestamp == self.last_timestamp:
                return

            # 새로운 chunk 발견 → 처음부터 다시 시작
            self.current_joint_chunk = joint_chunk
            self.current_step_index = 0
            self.last_timestamp = current_timestamp
            self.last_step_publish_time = None  # 즉시 첫 번째 step 발행
            
            self.get_logger().info(
                f"New joint_chunk loaded - timestamp: {current_timestamp}, "
                f"instruction: {data.get('instruction', 'N/A')}, "
                f"steps: {len(joint_chunk)}"
            )

        except json.JSONDecodeError as e:
            self.get_logger().error(f"JSON decode error: {e}")
        except FileNotFoundError:
            self.get_logger().debug(f"JSON file not found: {self.json_file_path}")
        except Exception as e:
            self.get_logger().error(f"Error reading joint_chunk: {e}")

    def publish_current_step(self):
        """현재 step을 발행하고 다음 step으로 이동"""
        if self.current_joint_chunk is None:
            return

        # 발행할 최대 step 개수 결정
        # - max_steps가 0 이하이면 chunk 전체 길이(len(self.current_joint_chunk)) 사용
        max_steps_to_publish = self.max_steps if self.max_steps is not None else len(self.current_joint_chunk)

        # 모든 step을 발행했는지 확인
        if self.current_step_index >= max_steps_to_publish:
            # 지정된 개수만큼 step 발행 완료 → 다음 chunk를 위해 상태 초기화
            self.get_logger().debug(
                f"Published {max_steps_to_publish} step(s). Waiting for next chunk. "
                f"(Total steps in chunk: {len(self.current_joint_chunk)})"
            )
            self.current_joint_chunk = None
            self.current_step_index = 0
            return

        # 현재 step 가져오기 (0번째, 1번째, ... 마지막 행까지 순차적으로 사용)
        step_action = self.current_joint_chunk[self.current_step_index]

        # step이 유효한지 확인
        # - 인덱스 0~3: joint1~joint4 위치
        # - 인덱스 4: gripper 스칼라 (선택, 없으면 그리퍼 명령 발행 안 함)
        if len(step_action) < 4:
            self.get_logger().warn(
                f"Step {self.current_step_index} has insufficient elements: {len(step_action)}"
            )
            self.current_step_index += 1
            return

        try:
            # 1. /joint_position_cmd 토픽으로 JointTrajectory 메시지 발행
            joint_position_msg = JointTrajectory()
            joint_position_msg.header = Header()
            joint_position_msg.header.stamp = self.get_clock().now().to_msg()
            joint_position_msg.header.frame_id = BASE_FRAME_ID

            joint_position_msg.joint_names = ["joint1", "joint2", "joint3", "joint4"]

            # JSON에 들어온 조인트 위치(pos)를 그대로 사용 (절대 위치 명령)
            target_positions = [
                float(step_action[0]),
                float(step_action[1]),
                float(step_action[2]),
                float(step_action[3]),
            ]

            point = JointTrajectoryPoint()
            point.positions = target_positions
            duration = DurationMsg()
            duration.sec = int(self.step_interval)
            duration.nanosec = int((self.step_interval - duration.sec) * 1e9)
            point.time_from_start = duration
            joint_position_msg.points = [point]

            self.joint_position_cmd_publisher.publish(joint_position_msg)

            # 2. /gripper_cmd 토픽으로 GripperCommand 메시지 발행
            # 인덱스 4: 그리퍼 position (정규화된 값 0~1)
            if len(step_action) >= 5:
                normalized_value = float(step_action[4])

                # 정규화된 값을 0~1 범위로 클램핑
                normalized_value = max(0.0, min(1.0, normalized_value))

                # 정규화된 값을 실제 그리퍼 position 범위로 매핑
                gripper_position = GRIPPER_POSITION_MIN + normalized_value * (
                    GRIPPER_POSITION_MAX - GRIPPER_POSITION_MIN
                )

                gripper_msg = GripperCommand()
                gripper_msg.position = gripper_position
                gripper_msg.max_effort = self.gripper_max_effort

                self.gripper_cmd_publisher.publish(gripper_msg)

            self.get_logger().debug(
                f"Published step {self.current_step_index}/{max_steps_to_publish - 1} - "
                f"joints: ({step_action[0]:.4f}, {step_action[1]:.4f}, "
                f"{step_action[2]:.4f}, {step_action[3]:.4f})"
                + (f", gripper(norm): {step_action[4]:.4f}" if len(step_action) >= 5 else "")
            )

            # 다음 step으로 이동 (다음 timer 콜백에서 다음 행 발행)
            self.current_step_index += 1

        except (ValueError, IndexError) as e:
            self.get_logger().error(f"Error publishing step {self.current_step_index}: {e}")
            self.current_step_index += 1


def main(args=None):
    rclpy.init(args=args)
    joint_chunk_pub_node = JointChunkPublisherNode()
    try:
        rclpy.spin(joint_chunk_pub_node)
    except KeyboardInterrupt:
        joint_chunk_pub_node.get_logger().info("Shutting down...")
    finally:
        joint_chunk_pub_node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

