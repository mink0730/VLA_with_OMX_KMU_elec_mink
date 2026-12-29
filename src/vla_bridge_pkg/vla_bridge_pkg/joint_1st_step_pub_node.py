#!/usr/bin/env python3
"""
Joint First-Step Publisher Node - action chunk (7x5) 중 필요한 step 만 골라 토픽 발행

[기능]
-------
이 노드는 latest_action_chunk.json 파일을 주기적으로 읽어서:
1. joint/action chunk (예: 7 steps x 5 dimensions)에서
   관절은 첫 번째 step, 그리퍼는 네 번째 step 만 사용
2. 선택한 step에서:
   - 인덱스 0~3을 **절대 조인트 위치(pos)** 로 해석하여,
     `/joint_position_cmd` 토픽으로 JointTrajectory 메시지 발행 (joint1~joint4)
   - 인덱스 4를 /gripper_cmd 토픽으로 GripperCommand 메시지 발행 (그리퍼 위치 스칼라)

[데이터 흐름]
-------------
latest_action_chunk.json 파일 (예: 7x5 형태)
    ↓
joint_1st_step_pub_node (JSON 파싱)
    ↓
    Step 0 (관절)   ─→ /joint_position_cmd
    Step 3 (그리퍼) ─→ /gripper_cmd

[사용 예시]
-----------
# 노드 실행
ros2 run vla_bridge_pkg joint_1st_step_pub_node

# JSON 파일 경로 지정
ros2 run vla_bridge_pkg joint_1st_step_pub_node --ros-args -p json_file_path:=/path/to/joint_chunk.json

# JSON 확인 주기 조정 (기본값: 1.0초)
ros2 run vla_bridge_pkg joint_1st_step_pub_node --ros-args -p read_period:=0.5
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
DEFAULT_READ_PERIOD = 1.0  # JSON 파일 읽기 주기 [s]
DEFAULT_GRIPPER_MAX_EFFORT = 20.0  # 그리퍼 최대 힘 [N]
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
        self.declare_parameter('gripper_max_effort', DEFAULT_GRIPPER_MAX_EFFORT)

        # 파라미터 가져오기
        json_file_path_param = self.get_parameter('json_file_path').get_parameter_value().string_value
        # 빈 문자열이면 기본값 사용
        self.json_file_path = json_file_path_param if json_file_path_param else DEFAULT_JSON_PATH
        self.read_period = self.get_parameter('read_period').get_parameter_value().double_value
        self.gripper_max_effort = self.get_parameter('gripper_max_effort').get_parameter_value().double_value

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

        # 타이머 생성 (주기적으로 JSON 파일 읽기 및 step 발행)
        self.timer = self.create_timer(self.read_period, self.timer_callback)

        self.get_logger().info(f"Joint Chunk Publisher Node initialized")
        self.get_logger().info(f"JSON file path: {self.json_file_path}")
        self.get_logger().info(f"Read period: {self.read_period} s")
        self.get_logger().info(f"Publishing to /joint_position_cmd and /gripper_cmd")

    def timer_callback(self):
        """타이머 콜백: JSON 파일 읽기 및 첫 번째 step 1회 발행"""
        # 1. 현재 joint_chunk가 없을 때만 새 chunk 확인
        if self.current_joint_chunk is None:
            self.check_and_load_new_chunk()
            # 새 chunk를 읽었으면 다음 타이머 콜백에서 첫 번째 step 발행
            return
        
        # 2. 현재 joint_chunk가 있으면, 첫 번째 step만 발행하고 chunk를 비움
        self.publish_first_step()
        # 이후 타이머 콜백에서 다시 check_and_load_new_chunk()를 통해
        # timestamp가 변경된 새로운 chunk가 들어올 때까지 대기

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

            # 새로운 chunk 발견 → 첫 번째 step만 발행 대상으로 설정
            self.current_joint_chunk = joint_chunk
            self.last_timestamp = current_timestamp
            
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

    def publish_first_step(self):
        """현재 chunk의 첫 번째 step(0번째 행)만 한번 발행"""
        if self.current_joint_chunk is None:
            return

        # 조인트는 0번째 행(첫 step), 그리퍼는 3번째 인덱스(4번째 step) 사용
        step_action = self.current_joint_chunk[0]
        gripper_step = self.current_joint_chunk[3] if len(self.current_joint_chunk) >= 4 else None

        # step이 유효한지 확인
        # - 인덱스 0~3: joint1~joint4 위치
        # - 인덱스 4: gripper 스칼라 (선택, 없으면 그리퍼 명령 발행 안 함)
        if len(step_action) < 4:
            self.get_logger().warn(
                f"First step has insufficient elements: {len(step_action)}"
            )
            self.current_joint_chunk = None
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
            duration.sec = 1
            duration.nanosec = 0
            point.time_from_start = duration
            joint_position_msg.points = [point]

            self.joint_position_cmd_publisher.publish(joint_position_msg)

            # 2. /gripper_cmd 토픽으로 GripperCommand 메시지 발행 (4번째 step 사용)
            if gripper_step and len(gripper_step) >= 5:
                gripper_position = float(gripper_step[4])

                # GRIPPER_POSITION_MIN ~ GRIPPER_POSITION_MAX 범위로 클램핑
                gripper_position = max(
                    GRIPPER_POSITION_MIN,
                    min(GRIPPER_POSITION_MAX, gripper_position),
                )

                gripper_msg = GripperCommand()
                gripper_msg.position = gripper_position
                gripper_msg.max_effort = self.gripper_max_effort

                self.gripper_cmd_publisher.publish(gripper_msg)
            
            self.get_logger().info(
                "Published step 1 (joints) + step 4 (gripper) - "
                f"joints: ({step_action[0]:.4f}, {step_action[1]:.4f}, "
                f"{step_action[2]:.4f}, {step_action[3]:.4f})"
                + (f", gripper(pos@step4): {float(gripper_step[4]):.4f}" if gripper_step and len(gripper_step) >= 5 else "")
            )

            # self.get_logger().debug(
            #     "Published FIRST step - "
            #     f"joints: ({step_action[0]:.4f}, {step_action[1]:.4f}, "
            #     f"{step_action[2]:.4f}, {step_action[3]:.4f})"
            #     + (f", gripper(norm): {step_action[4]:.4f}" if len(step_action) >= 5 else "")
            # )

            # 첫 번째 step만 발행했으므로, 현재 chunk를 비우고 다음 chunk를 기다림
            self.current_joint_chunk = None

        except (ValueError, IndexError) as e:
            self.get_logger().error(f"Error publishing first step: {e}")
            self.current_joint_chunk = None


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

