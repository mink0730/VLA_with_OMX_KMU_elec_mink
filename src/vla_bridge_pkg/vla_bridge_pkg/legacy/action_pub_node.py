#!/usr/bin/env python3
"""
Action Publisher Node - JSON 파일에서 action 값을 읽어서 토픽으로 발행

[기능]
-------
이 노드는 latest_action.json 파일을 주기적으로 읽어서:
1. action 배열의 인덱스 0-5를 /error_vector 토픽으로 TwistStamped 메시지 발행
2. action 배열의 인덱스 6을 /gripper_cmd 토픽으로 GripperCommand 메시지 발행

[데이터 흐름]
-------------
latest_action.json 파일
    ↓
action_pub_node (JSON 파싱 및 분리)
    ↓
    ├─→ /error_vector (TwistStamped) → test_node → MoveIt Servo
    └─→ /gripper_cmd (GripperCommand) → test_node → gripper_controller

[사용 예시]
-----------
# 노드 실행
ros2 run vla_bridge_pkg action_pub_node

# JSON 파일 경로 지정 (기본값: ~/vla/received_actions/latest_action.json)
ros2 run vla_bridge_pkg action_pub_node --ros-args -p json_file_path:=/path/to/action.json
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from geometry_msgs.msg import TwistStamped
from control_msgs.msg import GripperCommand
from std_msgs.msg import Header
import json
import os
from pathlib import Path


# 기본 설정
DEFAULT_JSON_PATH = os.path.expanduser("~/vla/received_actions/latest_action.json")
DEFAULT_READ_PERIOD = 0.01  # JSON 파일 읽기 주기 [s] (100Hz)
DEFAULT_GRIPPER_MAX_EFFORT = 10.0  # 그리퍼 최대 힘 [N]
BASE_FRAME_ID = "world"  # MoveIt Servo 설정과 동일
GRIPPER_POSITION_MIN = -0.01  # 최소값 [m]
GRIPPER_POSITION_MAX = 0.019  # 최대값 [m]


class ActionPublisherNode(Node):
    """JSON 파일에서 action 값을 읽어서 토픽으로 발행하는 노드"""

    def __init__(self):
        super().__init__('action_pub_node')
        qos_profile = QoSProfile(depth=10)

        # 파라미터 선언
        self.declare_parameter('json_file_path', DEFAULT_JSON_PATH)
        self.declare_parameter('read_period', DEFAULT_READ_PERIOD)
        self.declare_parameter('gripper_max_effort', DEFAULT_GRIPPER_MAX_EFFORT)

        # 파라미터 가져오기
        self.json_file_path = self.get_parameter('json_file_path').get_parameter_value().string_value
        self.read_period = self.get_parameter('read_period').get_parameter_value().double_value
        self.gripper_max_effort = self.get_parameter('gripper_max_effort').get_parameter_value().double_value

        # Publisher 생성
        self.error_vector_publisher = self.create_publisher(
            TwistStamped, "/error_vector", qos_profile
        )
        self.gripper_cmd_publisher = self.create_publisher(
            GripperCommand, "/gripper_cmd", qos_profile
        )

        # 마지막으로 읽은 타임스탬프 (중복 발행 방지)
        self.last_timestamp = None

        # 타이머 생성 (주기적으로 JSON 파일 읽기)
        self.timer = self.create_timer(self.read_period, self.read_and_publish_action)

        self.get_logger().info(f"Action Publisher Node initialized")
        self.get_logger().info(f"JSON file path: {self.json_file_path}")
        self.get_logger().info(f"Read period: {self.read_period} s")
        self.get_logger().info(f"Publishing to /error_vector and /gripper_cmd")

    def read_and_publish_action(self):
        """JSON 파일을 읽어서 action 값을 파싱하고 토픽으로 발행"""
        try:
            # JSON 파일 존재 확인
            if not os.path.exists(self.json_file_path):
                self.get_logger().debug(f"JSON file not found: {self.json_file_path}")
                return

            # JSON 파일 읽기
            with open(self.json_file_path, 'r') as f:
                data = json.load(f)

            # 타입 확인
            if data.get('type') != 'action':
                self.get_logger().debug(f"Not an action type: {data.get('type')}")
                return

            # action 배열 확인
            if 'action' not in data or not isinstance(data['action'], list):
                self.get_logger().warn("Invalid action format in JSON")
                return

            action = data['action']

            # action 배열 길이 확인 (7개여야 함)
            if len(action) != 7:
                self.get_logger().warn(
                    f"Action array length is {len(action)}, expected 7"
                )
                return

            # 타임스탬프 확인 (중복 발행 방지)
            current_timestamp = data.get('timestamp')
            if current_timestamp == self.last_timestamp:
                # 동일한 타임스탬프면 이미 발행한 것이므로 스킵
                return
            self.last_timestamp = current_timestamp

            # 1. /error_vector 토픽으로 TwistStamped 메시지 발행
            # 인덱스 0-2: linear (x, y, z)
            # 인덱스 3-5: angular (x, y, z)
            twist_msg = TwistStamped()
            twist_msg.header = Header()
            twist_msg.header.stamp = self.get_clock().now().to_msg()
            twist_msg.header.frame_id = BASE_FRAME_ID

            twist_msg.twist.linear.x = float(action[0])
            twist_msg.twist.linear.y = float(action[1])
            twist_msg.twist.linear.z = float(action[2])
            twist_msg.twist.angular.x = float(action[3])
            twist_msg.twist.angular.y = float(action[4])
            twist_msg.twist.angular.z = float(action[5])

            self.error_vector_publisher.publish(twist_msg)
            self.get_logger().debug(
                f"Published error_vector - linear: ({action[0]:.4f}, {action[1]:.4f}, {action[2]:.4f}), "
                f"angular: ({action[3]:.4f}, {action[4]:.4f}, {action[5]:.4f})"
            )

            # 2. /gripper_cmd 토픽으로 GripperCommand 메시지 발행
            # 인덱스 6: 그리퍼 position (정규화된 값 0~1)
            normalized_value = float(action[6])
            
            # 정규화된 값을 0~1 범위로 클램핑 (안전성 보장)
            if normalized_value < 0.0 or normalized_value > 1.0:
                self.get_logger().warn(
                    f"Normalized gripper value out of range: {normalized_value:.4f}, "
                    f"clamping to [0.0, 1.0]"
                )
            normalized_value = max(0.0, min(1.0, normalized_value))
            
            # 정규화된 값을 실제 그리퍼 position 범위로 매핑
            gripper_position = GRIPPER_POSITION_MIN + normalized_value * (GRIPPER_POSITION_MAX - GRIPPER_POSITION_MIN)
            
            gripper_msg = GripperCommand()
            gripper_msg.position = gripper_position
            gripper_msg.max_effort = self.gripper_max_effort

            self.gripper_cmd_publisher.publish(gripper_msg)
            self.get_logger().debug(
                f"Published gripper_cmd - normalized: {action[6]:.4f}, "
                f"position: {gripper_position:.4f}, max_effort: {self.gripper_max_effort:.1f}"
            )

            # 로그 출력 (선택적, 너무 자주 출력되면 주석 처리)
            self.get_logger().info(
                f"Action published - timestamp: {current_timestamp}, "
                f"instruction: {data.get('instruction', 'N/A')}"
            )

        except json.JSONDecodeError as e:
            self.get_logger().error(f"JSON decode error: {e}")
        except FileNotFoundError:
            self.get_logger().debug(f"JSON file not found: {self.json_file_path}")
        except Exception as e:
            self.get_logger().error(f"Error reading/publishing action: {e}")


def main(args=None):
    rclpy.init(args=args)
    action_pub_node = ActionPublisherNode()
    try:
        rclpy.spin(action_pub_node)
    except KeyboardInterrupt:
        action_pub_node.get_logger().info("Shutting down...")
    finally:
        action_pub_node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

