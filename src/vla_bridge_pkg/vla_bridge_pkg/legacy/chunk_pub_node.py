#!/usr/bin/env python3
"""
Action Chunk Publisher Node - JSON 파일에서 action_chunk (7x7)를 읽어서 순차적으로 토픽 발행

[기능]
-------
이 노드는 latest_action_chunk.json 파일을 주기적으로 읽어서:
1. action_chunk (7 steps x 7 dimensions)의 각 step을 순차적으로 발행
2. 각 step마다:
   - 인덱스 0-5를 /error_vector 토픽으로 TwistStamped 메시지 발행
   - 인덱스 6을 /gripper_cmd 토픽으로 GripperCommand 메시지 발행

[데이터 흐름]
-------------
latest_action_chunk.json 파일 (7x7 형태)
    ↓
chunk_pub_node (JSON 파싱 및 순차적 발행)
    ↓
    Step 0: ─→ /error_vector, /gripper_cmd
    Step 1: ─→ /error_vector, /gripper_cmd
    Step 2: ─→ /error_vector, /gripper_cmd
    ...
    Step 6: ─→ /error_vector, /gripper_cmd

[사용 예시]
-----------
# 노드 실행
ros2 run vla_bridge_pkg chunk_pub_node

# JSON 파일 경로 지정
ros2 run vla_bridge_pkg chunk_pub_node --ros-args -p json_file_path:=/path/to/action_chunk.json

# Step 발행 간격 조정 (기본값: 0.1초)
ros2 run vla_bridge_pkg chunk_pub_node --ros-args -p step_interval:=0.05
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
DEFAULT_JSON_PATH = os.path.expanduser("~/oft/openvla-oft-main/received_action_chunks/latest_action_chunk.json")
DEFAULT_READ_PERIOD = 0.1  # JSON 파일 읽기 주기 [s] (step_interval과 동일하게 설정)
DEFAULT_STEP_INTERVAL = 0.03  # 각 step 발행 간격 [s] (200ms)
DEFAULT_GRIPPER_MAX_EFFORT = 10.0  # 그리퍼 최대 힘 [N]
DEFAULT_MAX_STEPS = 3  # 발행할 최대 step 개수 (None이면 모든 step 발행)
BASE_FRAME_ID = "world"  # MoveIt Servo 설정과 동일
GRIPPER_POSITION_MIN = -0.005  # 최소값 [m]
GRIPPER_POSITION_MAX = 0.0183  # 최대값 [m]

class ActionChunkPublisherNode(Node):
    """JSON 파일에서 action_chunk (7x7)를 읽어서 순차적으로 토픽 발행하는 노드"""

    def __init__(self):
        super().__init__('chunk_pub_node')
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
        self.error_vector_publisher = self.create_publisher(
            TwistStamped, "/error_vector", qos_profile
        )
        self.gripper_cmd_publisher = self.create_publisher(
            GripperCommand, "/gripper_cmd", qos_profile
        )

        # 상태 변수
        self.last_timestamp = None  # 마지막으로 읽은 타임스탬프 (중복 발행 방지)
        self.current_action_chunk = None  # 현재 처리 중인 action_chunk
        self.current_step_index = 0  # 현재 발행할 step 인덱스
        self.last_step_publish_time = None  # 마지막 step 발행 시간

        # 타이머 생성 (주기적으로 JSON 파일 읽기 및 step 발행)
        self.timer = self.create_timer(self.read_period, self.timer_callback)

        self.get_logger().info(f"Action Chunk Publisher Node initialized")
        self.get_logger().info(f"JSON file path: {self.json_file_path}")
        self.get_logger().info(f"Read period: {self.read_period} s")
        self.get_logger().info(f"Step interval: {self.step_interval} s")
        self.get_logger().info(f"Max steps to publish: {self.max_steps if self.max_steps else 'all'}")
        self.get_logger().info(f"Publishing to /error_vector and /gripper_cmd")

    def timer_callback(self):
        """타이머 콜백: JSON 파일 읽기 및 순차적 step 발행"""
        # 1. 현재 action_chunk가 없을 때만 새 chunk 확인 (발행 중에는 새 chunk 로드 안 함)
        if self.current_action_chunk is None:
            self.check_and_load_new_chunk()
            # chunk를 읽었으면 다음 호출에서 발행됨 (last_step_publish_time이 None이므로)
            return
        
        # 2. 현재 action_chunk가 있고, 다음 step을 발행할 시간이 되었으면 발행
        current_time = self.get_clock().now().nanoseconds / 1e9
        
        # 첫 번째 step이거나, step_interval 시간이 지났으면 발행
        if (self.last_step_publish_time is None or 
            current_time - self.last_step_publish_time >= self.step_interval):
            self.publish_current_step()
            self.last_step_publish_time = current_time

    def check_and_load_new_chunk(self):
        """JSON 파일을 읽어서 새로운 action_chunk가 있는지 확인"""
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

            # action_chunk 확인 (7x7 형태 기대)
            if 'action' not in data or not isinstance(data['action'], list):
                self.get_logger().warn("Invalid action format in JSON")
                return

            action_chunk = data['action']

            # action_chunk가 배열의 배열인지 확인 (7 steps x 7 dims)
            if not isinstance(action_chunk[0], list):
                # 단일 action인 경우 (7차원) → 1x7로 변환
                if len(action_chunk) == 7:
                    action_chunk = [action_chunk]
                else:
                    self.get_logger().warn(
                        f"Invalid action_chunk format: expected 7x7 or 1x7, got {len(action_chunk)}"
                    )
                    return

            # 타임스탬프 확인 (새로운 chunk인지 확인)
            current_timestamp = data.get('timestamp')
            if current_timestamp != self.last_timestamp:
                # 새로운 chunk 발견 → 처음부터 다시 시작
                self.current_action_chunk = action_chunk
                self.current_step_index = 0
                self.last_timestamp = current_timestamp
                self.last_step_publish_time = None  # 즉시 첫 번째 step 발행
                
                self.get_logger().info(
                    f"New action_chunk loaded - timestamp: {current_timestamp}, "
                    f"instruction: {data.get('instruction', 'N/A')}, "
                    f"steps: {len(action_chunk)}"
                )

        except json.JSONDecodeError as e:
            self.get_logger().error(f"JSON decode error: {e}")
        except FileNotFoundError:
            self.get_logger().debug(f"JSON file not found: {self.json_file_path}")
        except Exception as e:
            self.get_logger().error(f"Error reading action_chunk: {e}")

    def publish_current_step(self):
        """현재 step을 발행하고 다음 step으로 이동"""
        if self.current_action_chunk is None:
            return

        # 발행할 최대 step 개수 결정
        max_steps_to_publish = self.max_steps if self.max_steps is not None else len(self.current_action_chunk)
        
        # 모든 step을 발행했는지 확인
        if self.current_step_index >= max_steps_to_publish:
            # 지정된 개수만큼 step 발행 완료
            self.get_logger().debug(
                f"Published {max_steps_to_publish} step(s). Waiting for new chunk. "
                f"(Total steps in chunk: {len(self.current_action_chunk)})"
            )
            self.current_action_chunk = None
            self.current_step_index = 0
            return

        # 현재 step 가져오기
        step_action = self.current_action_chunk[self.current_step_index]

        # step이 유효한지 확인 (최소 6개 요소 필요, 7개 권장)
        if len(step_action) < 6:
            self.get_logger().warn(
                f"Step {self.current_step_index} has insufficient elements: {len(step_action)}"
            )
            self.current_step_index += 1
            return

        try:
            # 1. /error_vector 토픽으로 TwistStamped 메시지 발행
            # 인덱스 0-2: linear (x, y, z)
            # 인덱스 3-5: angular (x, y, z)
            twist_msg = TwistStamped()
            twist_msg.header = Header()
            twist_msg.header.stamp = self.get_clock().now().to_msg()
            twist_msg.header.frame_id = BASE_FRAME_ID

            twist_msg.twist.linear.x = float(step_action[0]) 
            twist_msg.twist.linear.y = float(step_action[1]) 
            twist_msg.twist.linear.z = float(step_action[2]) 
            twist_msg.twist.angular.x = float(step_action[3])
            twist_msg.twist.angular.y = float(step_action[4])
            twist_msg.twist.angular.z = float(step_action[5])

            self.error_vector_publisher.publish(twist_msg)

            # 2. /gripper_cmd 토픽으로 GripperCommand 메시지 발행
            # 인덱스 6: 그리퍼 position (정규화된 값 0~1)
            if len(step_action) >= 7:
                normalized_value = float(step_action[6])
                
                # 정규화된 값을 0~1 범위로 클램핑
                normalized_value = max(0.0, min(1.0, normalized_value))
                
                # 정규화된 값을 실제 그리퍼 position 범위로 매핑
                gripper_position = GRIPPER_POSITION_MIN + normalized_value * (GRIPPER_POSITION_MAX - GRIPPER_POSITION_MIN)
                
                gripper_msg = GripperCommand()
                gripper_msg.position = gripper_position
                gripper_msg.max_effort = self.gripper_max_effort

                self.gripper_cmd_publisher.publish(gripper_msg)
            else:
                # gripper 값이 없으면 이전 값 유지 (발행하지 않음)
                pass

            self.get_logger().debug(
                f"Published step {self.current_step_index}/{len(self.current_action_chunk)-1} - "
                f"linear: ({step_action[0]:.4f}, {step_action[1]:.4f}, {step_action[2]:.4f}), "
                f"angular: ({step_action[3]:.4f}, {step_action[4]:.4f}, {step_action[5]:.4f})"
                + (f", gripper: {step_action[6]:.4f}" if len(step_action) >= 7 else "")
            )

            # 다음 step으로 이동
            self.current_step_index += 1

        except (ValueError, IndexError) as e:
            self.get_logger().error(f"Error publishing step {self.current_step_index}: {e}")
            self.current_step_index += 1


def main(args=None):
    rclpy.init(args=args)
    chunk_pub_node = ActionChunkPublisherNode()
    try:
        rclpy.spin(chunk_pub_node)
    except KeyboardInterrupt:
        chunk_pub_node.get_logger().info("Shutting down...")
    finally:
        chunk_pub_node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

