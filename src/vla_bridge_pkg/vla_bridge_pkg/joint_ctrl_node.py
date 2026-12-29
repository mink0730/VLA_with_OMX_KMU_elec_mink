#!/usr/bin/env python3
"""
Joint Control Node - joint_position_msg 메시지를 arm_controller로 전달

[기능]
-------
joint_position_msg 메시지를 arm_controller로 전달

[데이터 흐름]
-------------
1. joint_position_msg → joint_ctrl_node → /arm_controller/joint_trajectory (trajectory_msgs/JointTrajectory)
   ↓
   arm_controller → 실제 로봇 구동

[사용 예시]
-----------
# 노드 실행
ros2 run vla_bridge_pkg joint_ctrl_node

# 런치 파일로 실행
ros2 launch vla_bridge_pkg joint_ctrl.launch.py

[초기 위치로 이동하는 명령어]
---------------------------
# 방법 1: 조인트 궤적 토픽 직접 발행 (가장 간단하고 빠름)
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory '{joint_names: [joint1, joint2, joint3, joint4], points: [{positions: [0.0, 0.0, 0.0, 0.0], time_from_start: {sec: 3, nanosec: 0}}]}'
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.action import ActionClient
from trajectory_msgs.msg import JointTrajectory
from control_msgs.msg import GripperCommand
from control_msgs.action import GripperCommand as GripperCommandAction
from copy import deepcopy


# 토픽 / 액션 설정
ARM_CMD_INPUT_TOPIC = "/joint_position_cmd"                # joint_chunk_pub_node → 여기로 보냄
ARM_CONTROLLER_TOPIC = "/arm_controller/joint_trajectory"  # 이 노드 → arm_controller
GRIPPER_CMD_TOPIC = "/gripper_cmd"                         # joint_chunk_pub_node → 여기로 보냄
GRIPPER_ACTION_NAME = "gripper_controller/gripper_cmd"     # 이 노드 → gripper_controller 액션

# 위치 비교 허용 오차
ARM_POSITION_TOLERANCE = 0.0005   # 조인트 위치 비교
GRIPPER_POSITION_TOLERANCE = 0.00005  # 그리퍼 위치 비교 (더 촘촘)

class JointCtrlNode(Node):
    """joint_position_msg 메시지를 arm_controller로 전달하는 노드"""

    def __init__(self):
        super().__init__('joint_ctrl_node')
        qos_profile = QoSProfile(depth=10)

        # joint_position_cmd 구독자 생성 (JointTrajectory)
        self.joint_position_msg_subscriber = self.create_subscription(
            JointTrajectory, ARM_CMD_INPUT_TOPIC, self.joint_position_msg_callback, qos_profile
        )
        
        # 그리퍼 명령 구독자 생성 (GripperCommand)
        self.gripper_cmd_subscriber = self.create_subscription(
            GripperCommand, GRIPPER_CMD_TOPIC, self.gripper_cmd_callback, qos_profile
        )
        
        # arm_controller로 보낼 JointTrajectory 퍼블리셔
        self.arm_controller_publisher = self.create_publisher(
            JointTrajectory, ARM_CONTROLLER_TOPIC, qos_profile
        )
        
        # 그리퍼 액션 클라이언트 생성
        self.gripper_action_client = ActionClient(
            self, GripperCommandAction, GRIPPER_ACTION_NAME
        )
        
        # 이전에 컨트롤러에 보낸 명령을 저장하는 1-step 큐
        self.last_arm_cmd = None          # type: JointTrajectory | None
        self.last_gripper_cmd = None      # type: GripperCommand | None
        
        self.get_logger().info("JointCtrlNode initialized.")
        self.get_logger().info(f"Subscribing arm cmds on: {ARM_CMD_INPUT_TOPIC}")
        self.get_logger().info(f"Subscribing to gripper commands on: {GRIPPER_CMD_TOPIC}")
        self.get_logger().info(f"Publishing arm cmds to: {ARM_CONTROLLER_TOPIC}")
    
    def joint_position_msg_callback(self, msg):
        """
        joint_position_msg 입력 콜백
        - joint_chunk_pub_node에서 들어온 JointTrajectory를 이전 명령과 비교
        - 각 조인트 position 차이가 ARM_POSITION_TOLERANCE 이하면 이전 명령을 재사용
        - 그 외에는 새 명령을 arm_controller에 전달
        """
        if not msg.points:
            self.get_logger().warn("수신한 JointTrajectory에 points가 없습니다. 무시합니다.")
            return

        new_positions = list(msg.points[0].positions)

        # 기본은 새 명령 사용
        use_previous = False
        cmd_to_send = msg

        if self.last_arm_cmd is not None and self.last_arm_cmd.points:
            prev_positions = list(self.last_arm_cmd.points[0].positions)

            # 길이가 다르면 새 명령 사용
            if len(prev_positions) == len(new_positions):
                max_diff = max(abs(a - b) for a, b in zip(new_positions, prev_positions))
                if max_diff <= ARM_POSITION_TOLERANCE:
                    # 오차가 작으면 큐에 있는 이전 명령 사용
                    cmd_to_send = self.last_arm_cmd
                    use_previous = True

        # arm_controller로 퍼블리시
        self.arm_controller_publisher.publish(cmd_to_send)

        # 1-step 큐에 방금 컨트롤러에 보낸 명령을 저장
        self.last_arm_cmd = deepcopy(cmd_to_send)

        if use_previous:
            self.get_logger().debug(
                f"Arm cmd: 이전 큐 값 재사용 (max diff <= {ARM_POSITION_TOLERANCE})"
            )
        else:
            self.get_logger().debug("Arm cmd: 새 명령 사용")
    
    def gripper_cmd_callback(self, msg: GripperCommand):
        """
        그리퍼 명령 콜백 - 외부 토픽으로 받은 그리퍼 명령을 gripper controller 액션으로 전달
        
        [데이터 흐름]
        ------------
        외부 노드 → /gripper_cmd (control_msgs/GripperCommand)
        ↓
        joint_ctrl_node (gripper_cmd_callback)
        ↓
        gripper_controller/gripper_cmd (Action: control_msgs/GripperCommand)
        ↓
        gripper_controller → 실제 그리퍼 하드웨어
        
        [그리퍼 명령 예시]
        ----------------
        # 그리퍼 열기 (0.019m)
        ros2 topic pub /gripper_cmd control_msgs/msg/GripperCommand "{position: 0.019, max_effort: 100.0}"
        
        # 그리퍼 닫기 (-0.01m)
        ros2 topic pub /gripper_cmd control_msgs/msg/GripperCommand "{position: -0.01, max_effort: 100.0}"
        
        # 중간 위치
        ros2 topic pub /gripper_cmd control_msgs/msg/GripperCommand "{position: 0.005, max_effort: 100.0}"
        """
        # 1-step 큐에 저장된 이전 그리퍼 명령과 비교하여 사용할 명령 결정
        use_previous = False
        cmd_to_use = msg

        if self.last_gripper_cmd is not None:
            diff = abs(msg.position - self.last_gripper_cmd.position)
            if diff <= GRIPPER_POSITION_TOLERANCE:
                cmd_to_use = self.last_gripper_cmd
                use_previous = True

        # 그리퍼 액션 서버가 준비될 때까지 대기
        if not self.gripper_action_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().warn(
                f"그리퍼 액션서버 '{GRIPPER_ACTION_NAME}' 사용 불가능"
            )
            return
        
        # GripperCommand 메시지를 Action Goal로 변환
        goal_msg = GripperCommandAction.Goal()
        goal_msg.command.position = cmd_to_use.position
        goal_msg.command.max_effort = cmd_to_use.max_effort

        # 1-step 큐 업데이트 (지금 컨트롤러에 보낸 명령 저장)
        self.last_gripper_cmd = GripperCommand()
        self.last_gripper_cmd.position = cmd_to_use.position
        self.last_gripper_cmd.max_effort = cmd_to_use.max_effort
        
        self.get_logger().info(
            f"그리퍼 명령 수신 : position={cmd_to_use.position:.4f}, max_effort={cmd_to_use.max_effort:.1f}"
            + (" (이전 큐 값 사용)" if use_previous else " (새 값 사용)")
        )
        
        # 액션 Goal 전송
        send_goal_future = self.gripper_action_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self.gripper_goal_response_callback)
    
    def gripper_goal_response_callback(self, future):
        """그리퍼 액션 Goal 응답 콜백"""
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn("그리퍼 액션 Goal 거절됨")
            return
        
        self.get_logger().info("그리퍼 액션 Goal 수락됨, 실행 중...")
        
        # 결과 대기 (선택사항)
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.gripper_result_callback)
    
    def gripper_result_callback(self, future):
        """그리퍼 액션 결과 콜백"""
        try:
            result = future.result().result
            self.get_logger().info(
                f"Gripper action completed: position={result.position:.4f}, "
                f"effort={result.effort:.2f}, reached_goal={result.reached_goal}, "
                f"stalled={result.stalled}"
            )
        except Exception as e:
            self.get_logger().error(f"그리퍼 액션 결과 오류: {e}")
        


def main(args=None):
    rclpy.init(args=args)
    node = JointCtrlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("종료 중...")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

