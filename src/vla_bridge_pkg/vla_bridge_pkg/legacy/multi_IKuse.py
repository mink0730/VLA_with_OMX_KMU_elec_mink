#!/usr/bin/env python3
"""
Multi-Jacobian Test Node - End-effector 속도 명령을 MoveIt Servo로 전송

[기능]
-------
이 노드는 end-effector의 카테시안 속도 명령(TwistStamped)을 
/servo_node/delta_twist_cmds 토픽으로 발행합니다.

MoveIt Servo는 기본적으로 자코비안 행렬을 하나만 계산하기 때문에,
한 번 구하지 못하는 순간이 오면 문제가 발생할 수 있습니다.

이 노드는 다음과 같은 방법으로 문제를 해결합니다:
1. 현재 조인트 상태에서 자코비안 조건수를 먼저 체크 (단일 계산, 빠름)
2. 특이점에 가까운 경우에만 여러 조인트 각도에서 자코비안을 계산 (다중 계산, 느리지만 안정적)
3. 각 자코비안의 조건수를 계산하여 특이점 검출
4. 가장 안정적인 자코비안(조건수가 가장 작은 것)을 선택
5. 선택된 자코비안에 기반한 명령을 MoveIt Servo로 전달

[효율성 최적화]
---------------
- 대부분의 경우: 단일 자코비안 조건수만 체크하여 MoveIt Servo로 전달 (빠름)
- 특이점 감지 시에만: 다중 자코비안 계산을 수행하여 더 안정적인 해 선택 (느리지만 안정적)
- 조건수 임계값(SINGULARITY_CHECK_THRESHOLD) 이상이면 다중 계산 수행

MoveIt Servo는 이 명령을 받아서:
1. 자코비안 행렬을 계산하여 조인트 속도로 변환 (내부적으로)
2. 조인트 한계, 충돌 검사 등을 수행
3. joint_trajectory 메시지로 변환하여 arm_controller로 전달

[데이터 흐름]
-------------
1. 오차벡터 → test_node → /servo_node/delta_twist_cmds (geometry_msgs/TwistStamped)
   ↓
   MoveIt Servo (자코비안 계산 및 변환)
   ↓
   /arm_controller/joint_trajectory (trajectory_msgs/JointTrajectory)
   ↓
   arm_controller → 실제 로봇 구동

2. 그리퍼 명령 → test_node → gripper_controller/gripper_cmd (Action)
   ↓
   gripper_controller → 실제 그리퍼 하드웨어

[사용 예시]
-----------
# 노드 실행
ros2 run vla_bridge_pkg test_node

# 런치 파일로 실행 (servo.launch.py와 함께)
ros2 launch vla_bridge_pkg test.launch.py

[초기 위치로 이동하는 명령어]
---------------------------

# 방법 2: 조인트 궤적 토픽 직접 발행 (가장 간단하고 빠름)
ros2 topic pub --once /arm_controller/joint_trajectory trajectory_msgs/msg/JointTrajectory '{joint_names: [joint1, joint2, joint3, joint4], points: [{positions: [0.0, 0.0, 0.0, 0.0], time_from_start: {sec: 3, nanosec: 0}}]}'
"""

"""
        [테스트용 오차벡터 발행 예시]
        ============================
        
        중요: MoveIt Servo는 지속적인 명령이 필요하므로 반드시 -r 옵션으로 반복 발행해야 합니다!
        --once로 한 번만 발행하면 500ms 후 명령이 중단되어 로봇이 멈춥니다.
        
        # 터미널에서 /error_vector 토픽으로 TwistStamped 메시지 발행하여 테스트 가능
        
        # 예시 1: X 방향으로 이동 (0.05 m/s) - 반복 발행 필요 (1Hz)
        ros2 topic pub -r 1 /error_vector geometry_msgs/msg/TwistStamped "
        {
          header: {frame_id: 'world', stamp: {sec: 0, nanosec: 0}},
          twist: {
            linear: {x: 0.05, y: 0.0, z: 0.0},
            angular: {x: 0.0, y: 0.0, z: 0.0}
          }
        }"
        
        # 예시 2: Y 방향으로 이동 (0.03 m/s) - 반복 발행 필요 (1Hz)
        ros2 topic pub -r 1 /error_vector geometry_msgs/msg/TwistStamped "
        {
          header: {frame_id: 'world', stamp: {sec: 0, nanosec: 0}},
          twist: {
            linear: {x: 0.0, y: 0.03, z: 0.0},
            angular: {x: 0.0, y: 0.0, z: 0.0}
          }
        }"
        
        # 예시 3: Z 방향(위)으로 이동 (0.02 m/s) - 반복 발행 필요 (1Hz)
        ros2 topic pub -r 1 /error_vector geometry_msgs/msg/TwistStamped "
        {
          header: {frame_id: 'world', stamp: {sec: 0, nanosec: 0}},
          twist: {
            linear: {x: 0.0, y: 0.0, z: 0.02},
            angular: {x: 0.0, y: 0.0, z: 0.0}
          }
        }"
        
        # 예시 5: X, Y 방향 동시 이동 (대각선 이동) - 반복 발행 필요 (1Hz)
        ros2 topic pub -r 1 /error_vector geometry_msgs/msg/TwistStamped "
        {
          header: {frame_id: 'world', stamp: {sec: 0, nanosec: 0}},
          twist: {
            linear: {x: 0.04, y: 0.04, z: 0.0},
            angular: {x: 0.0, y: 0.0, z: 0.0}
          }
        }"
        
        # 예시 6: 정지 명령 (모든 속도 0) - 한 번만 발행
        ros2 topic pub --once /error_vector geometry_msgs/msg/TwistStamped "
        {
          header: {frame_id: 'world', stamp: {sec: 0, nanosec: 0}},
          twist: {
            linear: {x: 0.0, y: 0.0, z: 0.0},
            angular: {x: 0.0, y: 0.0, z: 0.0}
          }
        }"
        
        # 예시 7: 1초마다 반복 발행 (테스트용)
        ros2 topic pub -r 1 /error_vector geometry_msgs/msg/TwistStamped "
        {
          header: {frame_id: 'world', stamp: {sec: 0, nanosec: 0}},
          twist: {
            linear: {x: 0.05, y: 0.0, z: 0.0},
            angular: {x: 0.0, y: 0.0, z: 0.0}
          }
        }"
        
        # 토픽 모니터링
        ros2 topic echo /error_vector
        ros2 topic echo /servo_node/delta_twist_cmds
        """

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.action import ActionClient
from geometry_msgs.msg import TwistStamped
from control_msgs.msg import GripperCommand, JointJog
from control_msgs.action import GripperCommand as GripperCommandAction
from std_msgs.msg import Header
from std_srvs.srv import Trigger  # MoveIt Servo 시작/중지 서비스 호출 용도
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory
import numpy as np
from typing import Optional, Tuple



# 토픽 설정
ARM_CMD_TOPIC = "/servo_node/delta_twist_cmds"  # 카테시안 속도 명령 토픽
ARM_JOINT_CMD_TOPIC = "/servo_node/delta_joint_cmds"  # 조인트 속도 명령 토픽 (대체용)
GRIPPER_CMD_TOPIC = "/gripper_cmd"  # 그리퍼 명령 입력 토픽
BASE_FRAME_ID = "world"  # MoveIt Servo 설정은 "world"
GRIPPER_ACTION_NAME = "gripper_controller/gripper_cmd"  # 그리퍼 액션 서버 이름
ARM_CTRL_TIMER_PERIOD = 0.01  # 말단 직선 속도 명령 발행 주기 [s] (100Hz, MoveIt Servo의 publish_period와 동일)
Error_Threshold = 0.0001  # [m] - 매우 낮게 설정하여 거의 모든 오차에 반응
P_gain = 1.0 # P 게인 증가 (yaml에서 scale이 증가했으므로 더 빠른 반응)
Max_Command_Value = 1.0  # MoveIt Servo의 최대 unitless 값
COMMAND_TIMEOUT = 0.5  # 오차벡터 미수신 시 타임아웃 [s] (500ms)
MAX_JOINT_VELOCITY = 3.0  # 최대 조인트 속도 [rad/s]
SERVO_RESPONSE_TIMEOUT = 0.05  # MoveIt Servo 응답 대기 시간 [s] (50ms) - 이 시간 내에 joint_trajectory가 발행되지 않으면 실패로 간주

# 다중 자코비안 계산 파라미터
NUM_JACOBIAN_TRIALS = 3  # 여러 번 계산할 자코비안 개수 (특이점 감지 시에만 사용)
JACOBIAN_PERTURBATION_SCALE = 0.01  # 조인트 각도 미소 변화량 [rad] (자코비안 다양성을 위해)
MAX_CONDITION_NUMBER = 1000.0  # 최대 조건수 (이보다 크면 특이점에 가까움)
MIN_CONDITION_NUMBER = 1.0  # 최소 조건수 (이보다 작으면 비정상)
# 특이점 감지 임계값: 매우 높게 설정하여 거의 감지되지 않도록 함
# 대부분의 경우 MoveIt Servo가 처리하고, 정말 극단적인 특이점에서만 다중 자코비안 계산 수행
# MoveIt Servo가 자코비안을 못 구할 때만 대체 방식 사용
SINGULARITY_CHECK_THRESHOLD = 10000.0  # 매우 높은 값으로 설정하여 거의 항상 MoveIt Servo 사용
JOINT_NAMES = ["joint1", "joint2", "joint3", "joint4"]

class TestNode(Node):
    """End-effector 속도 명령을 MoveIt Servo로 전송하는 노드"""

    def __init__(self):
        super().__init__('test_node')
        qos_profile = QoSProfile(depth=10)

        # start_servo 서비스를 호출하여 MoveIt Servo를 명시적으로 활성화해야 함
        # MoveIt Servo는 기본적으로 비활성화 상태로 시작되며, start_servo 서비스를 호출해야 명령을 처리함
        self.servo_start_client_ = self.create_client(
            Trigger, "/servo_node/start_servo"
        )
        self.servo_stop_client_ = self.create_client(
            Trigger, "/servo_node/stop_servo"
        )

        #오차벡터 입력 구독자 생성
        self.error_vector_subscriber = self.create_subscription(
            TwistStamped, "/error_vector", self.error_vector_callback, qos_profile
        )

        # 입력 제어 속도 발행 Publisher 생성 (말단 직선 속도)
        self.cartes_vel_publisher = self.create_publisher(
            TwistStamped, ARM_CMD_TOPIC, qos_profile
        )
        
        # 조인트 속도 명령 발행 Publisher 생성 (MoveIt Servo가 계산 실패 시 사용)
        self.joint_vel_publisher = self.create_publisher(
            JointJog, ARM_JOINT_CMD_TOPIC, qos_profile
        )
        
        # 그리퍼 명령 구독자 생성
        self.gripper_cmd_subscriber = self.create_subscription(
            GripperCommand, GRIPPER_CMD_TOPIC, self.gripper_cmd_callback, qos_profile
        )
        
        # 그리퍼 액션 클라이언트 생성
        self.gripper_action_client = ActionClient(
            self, GripperCommandAction, GRIPPER_ACTION_NAME
        )
        
        # 공유할 TwistStamped 메시지 정의 (오차벡터 구독자가 받아서 servo 노드에 퍼블리시)
        self.error_twist_msg = TwistStamped()
        self.error_twist_msg.header = Header()
        self.error_twist_msg.header.frame_id = BASE_FRAME_ID
        self.error_twist_msg_received = False  # 메시지 수신 여부 플래그
        self.last_msg_time = None  # 마지막 오차벡터 수신 시간 추적
        
        # 조인트 상태 구독자 (자코비안 계산을 위해 필요)
        self.joint_state_subscriber = self.create_subscription(
            JointState, "/joint_states", self.joint_state_callback, qos_profile
        )
        self.current_joint_positions = [0.0] * 4  # 현재 조인트 위치
        self.joint_state_received = False
        
        # MoveIt Servo 응답 모니터링 (실패 감지용)
        self.joint_trajectory_subscriber = self.create_subscription(
            JointTrajectory, "/arm_controller/joint_trajectory", self.joint_trajectory_callback, qos_profile
        )
        self.last_cartesian_command_time = None  # 마지막 카테시안 명령 발행 시간
        self.servo_response_received = False  # MoveIt Servo 응답 수신 여부
        self.servo_failure_detected = False  # MoveIt Servo 실패 감지 플래그
        self.consecutive_failures = 0  # 연속 실패 횟수
        self.failure_threshold = 2  # 연속 실패 횟수 임계값 (이 이상이면 다중 자코비안 계산 사용)
        
        # 다중 계산 사용 여부 추적 (디버깅용)
        self.multi_jacobian_used_count = 0  # 다중 계산 사용 횟수
        self.single_jacobian_used_count = 0  # 단일 계산 사용 횟수
        
        # MoveIt Servo 연결 및 시작
        self.connect_and_start_servo()

        # 10ms마다 말단 직선 속도 명령 발행 하는 타이머 생성
        self.timer = self.create_timer(ARM_CTRL_TIMER_PERIOD, self.publish_cartes_vel_callback)
        
        self.get_logger().info(f"Test Node initialized. Publishing {ARM_CMD_TOPIC}")
        self.get_logger().info(f"Subscribing to gripper commands on: {GRIPPER_CMD_TOPIC}")
        self.get_logger().info("Publishing end-effector velocity commands...")
    
    def connect_and_start_servo(self):
        """
        MoveIt Servo 서비스 연결 및 시작
        서비스 연결 대기 → 서비스 호출 → 결과 확인의 순서로 MoveIt Servo 활성화
        MoveIt Servo는 기본적으로 비활성화 상태이며, start_servo 서비스를 호출해야만
        delta_twist_cmds 토픽의 명령을 처리하고 joint_trajectory를 생성함
        """
        # start_servo 서비스 연결 대기
        self.get_logger().info("/servo_node/start_servo 서비스 연결 대기")
        if not self.servo_start_client_.wait_for_service(timeout_sec=10.0):
            self.get_logger().error(
                "/servo_node/start_servo 서비스 연결 실패"
            )
            return
        
        self.get_logger().info("/servo_node/start_servo 서비스 연결 성공")
        
        # start_servo 서비스 호출
        request = Trigger.Request()
        future = self.servo_start_client_.call_async(request)
        
        # 결과 대기
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        if future.done():
            try:
                response = future.result()
                self.get_logger().info("MoveIt Servo 시작 성공")
            except Exception as e:
                self.get_logger().error(f"MoveIt Servo 시작 실패: {e}")
        else:
            self.get_logger().error("MoveIt Servo 시작 실패: 연결 시간 초과")
    
    def stop_servo(self):
        """MoveIt Servo 중지"""
        if self.servo_stop_client_.wait_for_service(timeout_sec=1.0):
            request = Trigger.Request()
            future = self.servo_stop_client_.call_async(request)
            rclpy.spin_until_future_complete(self, future, timeout_sec=1.0)
            if future.done():
                try:
                    response = future.result()
                    self.get_logger().info("MoveIt Servo 중지 성공")
                except Exception as e:
                    self.get_logger().warn(f"오류로 인한 MoveIt Servo 중지 실패: {e}")
    

    def joint_state_callback(self, msg: JointState):
        """조인트 상태 콜백 - 자코비안 계산을 위해 현재 조인트 위치 저장"""
        try:
            # Open Manipulator X의 조인트 순서에 맞게 추출
            joint_dict = {name: pos for name, pos in zip(msg.name, msg.position)}
            
            for i, joint_name in enumerate(JOINT_NAMES):
                if joint_name in joint_dict:
                    self.current_joint_positions[i] = joint_dict[joint_name]
            
            self.joint_state_received = True
        except Exception as e:
            self.get_logger().warn(f"조인트 상태 처리 오류: {e}")
    
    def joint_trajectory_callback(self, msg: JointTrajectory):
        """MoveIt Servo의 joint_trajectory 콜백 - Servo가 명령을 처리했는지 확인"""
        # MoveIt Servo가 정상적으로 응답한 것으로 간주
        self.servo_response_received = True
        self.consecutive_failures = 0  # 연속 실패 횟수 리셋
        self.servo_failure_detected = False
    
    def error_vector_callback(self, msg):
        """오차벡터 입력 콜백 - TwistStamped 메시지를 받아서 저장"""
        # 받은 TwistStamped 메시지를 그대로 저장
        self.error_twist_msg = msg
        # 타임스탬프 업데이트
        self.error_twist_msg.header.stamp = self.get_clock().now().to_msg()
        self.error_twist_msg.header.frame_id = BASE_FRAME_ID
        self.error_twist_msg_received = True
        self.last_msg_time = self.get_clock().now()  # 마지막 수신 시간 기록
        
        self.get_logger().info(
            f"오차벡터 수신 - linear: ({msg.twist.linear.x:.3f}, {msg.twist.linear.y:.3f}, {msg.twist.linear.z:.3f}), "
            f"angular: ({msg.twist.angular.x:.3f}, {msg.twist.angular.y:.3f}, {msg.twist.angular.z:.3f})"
        )
    
    def gripper_cmd_callback(self, msg: GripperCommand):
        """
        그리퍼 명령 콜백 - 외부 토픽으로 받은 그리퍼 명령을 gripper controller 액션으로 전달
        
        [데이터 흐름]
        ------------
        외부 노드 → /gripper_cmd (control_msgs/GripperCommand)
        ↓
        test_node (gripper_cmd_callback)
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
        # 그리퍼 액션 서버가 준비될 때까지 대기
        if not self.gripper_action_client.wait_for_server(timeout_sec=1.0):
            self.get_logger().warn(
                f"그리퍼 액션서버 '{GRIPPER_ACTION_NAME}' 사용 불가능"
            )
            return
        
        # GripperCommand 메시지를 Action Goal로 변환
        goal_msg = GripperCommandAction.Goal()
        goal_msg.command.position = msg.position
        goal_msg.command.max_effort = msg.max_effort
        
        self.get_logger().info(
            f"그리퍼 명령 수신 : position={msg.position:.4f}, max_effort={msg.max_effort:.1f}"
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
        


    def compute_jacobian_matrix(self, joint_angles: np.ndarray) -> Optional[np.ndarray]:
        """
        현재 조인트 각도에서 자코비안 행렬 계산
        
        Args:
            joint_angles: 조인트 각도 배열 [q1, q2, q3, q4]
        
        Returns:
            J: 자코비안 행렬 (6x4) - [선형 속도 3x4; 각속도 3x4]
            None이면 계산 실패
        """
        try:
            epsilon = 1e-6
            J_linear = np.zeros((3, 4))
            J_angular = np.zeros((3, 4))
            
            # 순기구학 함수 (Open Manipulator X의 DH 파라미터 기반)
            def forward_kinematics(q):
                """순기구학으로 end-effector 위치와 방향 계산"""
                # Open Manipulator X의 DH 파라미터
                a1, d1, a2, d2 = 0.012, 0.017, 0.0, 0.0595
                a3, d3, a4, d4 = 0.024, 0.128, 0.124, 0.0
                
                # 위치 계산
                x = (a1 + d4*np.cos(q[2] + q[3]) + a4*np.cos(q[2] + q[3]) + 
                     a3*np.cos(q[2])) * np.cos(q[0])
                y = (a1 + d4*np.cos(q[2] + q[3]) + a4*np.cos(q[2] + q[3]) + 
                     a3*np.cos(q[2])) * np.sin(q[0])
                z = d1 + d2 + d3 + d4*np.sin(q[2] + q[3]) + a4*np.sin(q[2] + q[3]) + a3*np.sin(q[2])
                
                pos = np.array([x, y, z])
                
                # 각속도는 z축 회전 (joint1), y축 회전 (joint2, joint3, joint4)
                # 간단히 각 조인트 축 방향으로 계산
                angular = np.array([
                    np.sin(q[1] + q[2] + q[3]),  # joint1의 z축 회전 기여
                    np.cos(q[0]) * (np.cos(q[1]) + np.cos(q[1] + q[2]) + np.cos(q[1] + q[2] + q[3])),  # joint2,3,4의 y축 회전
                    np.sin(q[0]) * (np.cos(q[1]) + np.cos(q[1] + q[2]) + np.cos(q[1] + q[2] + q[3]))   # joint2,3,4의 y축 회전
                ])
                
                return pos, angular
            
            base_pos, base_angular = forward_kinematics(joint_angles)
            
            # 각 조인트에 대해 수치 미분
            for i in range(4):
                q_perturbed = joint_angles.copy()
                q_perturbed[i] += epsilon
                perturbed_pos, perturbed_angular = forward_kinematics(q_perturbed)
                
                J_linear[:, i] = (perturbed_pos - base_pos) / epsilon
                J_angular[:, i] = (perturbed_angular - base_angular) / epsilon
            
            # 자코비안 행렬 결합 (6x4)
            J = np.vstack([J_linear, J_angular])
            
            return J
            
        except Exception as e:
            self.get_logger().warn(f"자코비안 행렬 계산 실패: {e}")
            return None
    
    def compute_jacobian_condition_number(self, joint_angles: np.ndarray) -> Optional[float]:
        """
        현재 조인트 각도에서 자코비안의 조건수(condition number) 계산
        
        Args:
            joint_angles: 조인트 각도 배열 [q1, q2, q3, q4]
        
        Returns:
            condition_number: 자코비안의 조건수 (None이면 계산 실패)
        """
        J = self.compute_jacobian_matrix(joint_angles)
        if J is None:
            return None
        
        try:
            # 선형 자코비안만 사용하여 조건수 계산 (일반적으로 더 중요)
            J_linear = J[:3, :]
            
            # 조건수 계산 (특이값 분해 사용)
            U, s, Vt = np.linalg.svd(J_linear)
            if np.any(s < 1e-10):  # 특이점 (rank deficient)
                return None
            
            condition_number = np.max(s) / np.min(s)
            return condition_number
            
        except Exception as e:
            self.get_logger().warn(f"조건수 계산 실패: {e}")
            return None
    
    def compute_joint_velocity_from_cartesian(
        self, 
        cartesian_velocity: np.ndarray, 
        joint_angles: np.ndarray,
        use_damped_least_squares: bool = True,
        damping_factor: float = 0.01
    ) -> Optional[np.ndarray]:
        """
        카테시안 속도를 조인트 속도로 변환 (자코비안 역행렬 사용)
        
        Args:
            cartesian_velocity: 카테시안 속도 벡터 [vx, vy, vz, wx, wy, wz] 또는 [vx, vy, vz]
            joint_angles: 현재 조인트 각도 [q1, q2, q3, q4]
            use_damped_least_squares: Damped Least Squares 사용 여부
            damping_factor: DLS 댐핑 계수
        
        Returns:
            joint_velocity: 조인트 속도 벡터 [q1_dot, q2_dot, q3_dot, q4_dot] (None이면 실패)
        """
        J = self.compute_jacobian_matrix(joint_angles)
        if J is None:
            return None
        
        try:
            # 카테시안 속도 크기 확인
            if len(cartesian_velocity) == 3:
                # 선형 속도만 있는 경우
                v_ee = cartesian_velocity
                J_use = J[:3, :]  # 선형 자코비안만 사용
            elif len(cartesian_velocity) == 6:
                # 선형 + 각속도
                v_ee = cartesian_velocity
                J_use = J
            else:
                self.get_logger().warn(f"잘못된 카테시안 속도 차원: {len(cartesian_velocity)}")
                return None
            
            if use_damped_least_squares:
                # Damped Least Squares (DLS) 방법
                # q_dot = J^T * (J * J^T + lambda^2 * I)^(-1) * v_ee
                JJT = J_use @ J_use.T
                damping_matrix = (damping_factor ** 2) * np.eye(JJT.shape[0])
                J_pseudo = J_use.T @ np.linalg.inv(JJT + damping_matrix)
                joint_velocity = J_pseudo @ v_ee
            else:
                # 일반 역행렬 (특이점에서 문제 발생 가능)
                if J_use.shape[0] == J_use.shape[1]:
                    # 정사각 행렬
                    J_inv = np.linalg.inv(J_use)
                else:
                    # 비정사각 행렬 (의사역행렬)
                    J_pseudo = np.linalg.pinv(J_use)
                    joint_velocity = J_pseudo @ v_ee
                    return joint_velocity
                
                joint_velocity = J_inv @ v_ee
            
            return joint_velocity
            
        except Exception as e:
            self.get_logger().warn(f"조인트 속도 계산 실패: {e}")
            return None
    
    def check_singularity_risk(self, joint_angles: np.ndarray) -> Tuple[bool, Optional[float]]:
        """
        현재 조인트 각도에서 특이점 위험도를 체크
        
        Args:
            joint_angles: 조인트 각도 배열 [q1, q2, q3, q4]
        
        Returns:
            (is_singularity_risk, condition_number): 
                - is_singularity_risk: True이면 특이점 위험, 다중 계산 필요
                - condition_number: 자코비안 조건수 (None이면 계산 실패)
        """
        condition_number = self.compute_jacobian_condition_number(joint_angles)
        
        if condition_number is None:
            # 계산 실패 시에는 MoveIt Servo에 위임 (특이점으로 간주하지 않음)
            # None을 반환하면 원본 카테시안 메시지를 사용
            return False, None
        
        # 조건수가 임계값보다 크면 특이점 위험으로 간주
        # 하지만 임계값을 높게 설정했으므로 대부분의 경우 False 반환 (MoveIt Servo 사용)
        is_risk = condition_number > SINGULARITY_CHECK_THRESHOLD
        
        return is_risk, condition_number
    
    def compute_best_jacobian_solution(
        self, 
        base_twist: TwistStamped
    ) -> Tuple[Optional[TwistStamped], Optional[JointJog]]:
        """
        명령 발행 전에 특이점 사전 체크 및 MoveIt Servo 실패 감지
        
        두 가지 방식으로 실패 감지:
        1. 사전 체크: 현재 조인트 상태에서 특이점 위험 확인 → 즉시 다중 자코비안 계산
        2. 사후 체크: MoveIt Servo 응답 없음 확인 → 연속 실패 시 다중 자코비안 계산
        
        Args:
            base_twist: 기본 TwistStamped 메시지
        
        Returns:
            (best_twist, best_joint_vel):
                - best_twist: 카테시안 속도 명령 (정상일 때 사용, None이면 조인트 속도 사용)
                - best_joint_vel: 조인트 속도 명령 (특이점일 때 사용, None이면 카테시안 속도 사용)
        """
        if not self.joint_state_received:
            # 조인트 상태가 없으면 원본 카테시안 메시지 반환
            self.single_jacobian_used_count += 1
            return base_twist, None
        
        base_joint_angles = np.array(self.current_joint_positions)
        
        # 카테시안 속도 벡터 추출
        cart_vel = np.array([
            base_twist.twist.linear.x,
            base_twist.twist.linear.y,
            base_twist.twist.linear.z,
            base_twist.twist.angular.x,
            base_twist.twist.angular.y,
            base_twist.twist.angular.z
        ])
        
        # 1. 사전 체크: 현재 조인트 상태에서 특이점 위험 확인
        # MoveIt Servo의 emergency stop을 예방하기 위해 미리 체크
        condition_number = self.compute_jacobian_condition_number(base_joint_angles)
        
        # MoveIt Servo의 특이점 임계값과 유사한 조건 사용
        # lower_singularity_threshold: 15.0, hard_stop_singularity_threshold: 30.0
        # 조건수가 높으면 MoveIt Servo가 emergency stop할 가능성이 높음
        # 임계값을 더 낮춰서 (10.0) 더 일찍 감지하도록 설정
        SINGULARITY_PREVENTION_THRESHOLD = 10.0  # MoveIt Servo보다 더 낮은 임계값으로 조기 감지
        
        # 조건수 출력 (디버깅용 - 매번 출력하여 문제 파악)
        if condition_number is not None:
            if condition_number > SINGULARITY_PREVENTION_THRESHOLD:
                self.get_logger().warn(
                    f"특이점 위험 감지 (조건수: {condition_number:.2f} > {SINGULARITY_PREVENTION_THRESHOLD}). "
                    f"MoveIt Servo emergency stop 예방을 위해 다중 자코비안 계산 사용."
                )
                # 즉시 다중 자코비안 계산 수행
                return self.compute_multi_jacobian_solution(base_twist, base_joint_angles, cart_vel)
            else:
                # 정상 범위이지만 조건수 출력 (10번마다)
                if self.single_jacobian_used_count % 10 == 0:
                    self.get_logger().debug(
                        f"조건수 정상: {condition_number:.2f} (임계값: {SINGULARITY_PREVENTION_THRESHOLD})"
                    )
        else:
            # 조건수 계산 실패 - 특이점일 가능성 높음
            self.get_logger().warn(
                "조건수 계산 실패 (특이점 가능성). 다중 자코비안 계산 사용."
            )
            return self.compute_multi_jacobian_solution(base_twist, base_joint_angles, cart_vel)
        
        # 2. 사후 체크: MoveIt Servo 실패 감지 로직
        # 카테시안 명령을 발행한 후 일정 시간 내에 joint_trajectory가 발행되지 않으면 실패로 간주
        current_time = self.get_clock().now()
        
        # MoveIt Servo 응답 확인
        if self.last_cartesian_command_time is not None:
            time_since_command = (current_time - self.last_cartesian_command_time).nanoseconds / 1e9
            
            # 응답 타임아웃 체크 (50ms)
            if time_since_command > SERVO_RESPONSE_TIMEOUT:
                if not self.servo_response_received:
                    # MoveIt Servo가 응답하지 않음 - 실패로 간주
                    self.consecutive_failures += 1
                    self.get_logger().debug(
                        f"MoveIt Servo 응답 없음 (연속 실패: {self.consecutive_failures}/{self.failure_threshold})"
                    )
                    
                    # 연속 실패 횟수가 임계값을 초과하면 다중 자코비안 계산 사용
                    if self.consecutive_failures >= self.failure_threshold:
                        self.servo_failure_detected = True
                        self.get_logger().warn(
                            f"MoveIt Servo 실패 감지 (연속 {self.consecutive_failures}회). "
                            f"다중 자코비안 계산으로 대체합니다."
                        )
                else:
                    # 응답을 받았으면 실패 횟수 리셋
                    self.consecutive_failures = 0
                    self.servo_failure_detected = False
                    self.servo_response_received = False  # 다음 체크를 위해 리셋
        
        # MoveIt Servo 실패가 감지되었거나, 실패가 연속으로 발생하면 다중 자코비안 계산 수행
        if self.servo_failure_detected or self.consecutive_failures >= self.failure_threshold:
            # 다중 자코비안 계산 수행
            return self.compute_multi_jacobian_solution(base_twist, base_joint_angles, cart_vel)
        
        # 정상 상태: MoveIt Servo에 위임
        self.single_jacobian_used_count += 1
        return base_twist, None
    
    def compute_multi_jacobian_solution(
        self, 
        base_twist: TwistStamped,
        base_joint_angles: np.ndarray,
        cart_vel: np.ndarray
    ) -> Tuple[Optional[TwistStamped], Optional[JointJog]]:
        """
        다중 자코비안 계산으로 조인트 속도 명령 생성
        (MoveIt Servo 실패 시 사용)
        """
        best_condition_number = float('inf')
        best_joint_velocity = None
        valid_solutions = []
        
        # 여러 조인트 각도 변형을 시도
        for trial in range(NUM_JACOBIAN_TRIALS):
            # 조인트 각도에 미소 변화 적용 (다양한 자코비안 계산을 위해)
            if trial == 0:
                # 첫 번째 시도: 현재 조인트 각도 그대로
                test_joint_angles = base_joint_angles.copy()
            else:
                # 이후 시도: 미소 변화 적용
                perturbation = np.random.normal(0, JACOBIAN_PERTURBATION_SCALE, size=4)
                test_joint_angles = base_joint_angles + perturbation
            
            # 자코비안 조건수 계산
            test_condition_number = self.compute_jacobian_condition_number(test_joint_angles)
            
            if test_condition_number is None:
                continue
            
            # 조건수가 유효한 범위인지 확인
            if test_condition_number < MIN_CONDITION_NUMBER or test_condition_number > MAX_CONDITION_NUMBER:
                continue
            
            # 카테시안 속도를 조인트 속도로 변환
            joint_vel = self.compute_joint_velocity_from_cartesian(
                cart_vel, 
                test_joint_angles,
                use_damped_least_squares=True
            )
            
            if joint_vel is None:
                continue
            
            # 속도 제한 적용
            joint_vel = np.clip(joint_vel, -MAX_JOINT_VELOCITY, MAX_JOINT_VELOCITY)
            
            valid_solutions.append((test_condition_number, test_joint_angles, joint_vel))
            
            # 가장 작은 조건수(가장 안정적인 자코비안) 선택
            if test_condition_number < best_condition_number:
                best_condition_number = test_condition_number
                best_joint_velocity = joint_vel
        
        self.multi_jacobian_used_count += 1
        
        if best_joint_velocity is None:
            # 유효한 해를 찾지 못했을 경우 원본 카테시안 메시지 반환
            self.get_logger().warn(
                f"다중 자코비안 계산 실패. 원본 카테시안 메시지 사용. "
                f"시도 횟수: {NUM_JACOBIAN_TRIALS}, 유효 해 개수: {len(valid_solutions)}"
            )
            return base_twist, None
        
        # 조인트 속도 명령 생성
        joint_jog_msg = JointJog()
        joint_jog_msg.header = Header()
        joint_jog_msg.header.stamp = base_twist.header.stamp
        joint_jog_msg.header.frame_id = BASE_FRAME_ID
        joint_jog_msg.joint_names = JOINT_NAMES
        joint_jog_msg.velocities = best_joint_velocity.tolist()
        
        self.get_logger().debug(
            f"다중 자코비안 계산 완료: 최적 조건수 {best_condition_number:.2f} "
            f"(유효 해: {len(valid_solutions)}개), 조인트 속도로 변환됨"
        )
        
        # 주기적으로 통계 출력 (100회마다)
        total_checks = self.single_jacobian_used_count + self.multi_jacobian_used_count
        if total_checks % 100 == 0 and total_checks > 0:
            multi_ratio = (self.multi_jacobian_used_count / total_checks) * 100
            self.get_logger().info(
                f"자코비안 계산 통계: MoveIt Servo {self.single_jacobian_used_count}회, "
                f"다중 자코비안 {self.multi_jacobian_used_count}회 ({multi_ratio:.1f}%)"
            )
        
        # 조인트 속도 명령 반환
        return None, joint_jog_msg
    
    def publish_cartes_vel_callback(self):
        """
        End-effector 직선 속도 명령 발행 - 오차벡터 구독자가 받은 메시지를 MoveIt Servo 노드에 퍼블리시
        
        동작 방식:
        - 오차벡터가 수신되면 지속적으로 명령 발행 (MoveIt Servo가 동작하려면 필요)
        - 마지막 오차벡터 수신으로부터 500ms 이상 경과하면 발행 중단
        - 여러 자코비안을 계산하여 가장 안정적인 것을 선택
        - MoveIt Servo의 incoming_command_timeout(100ms)이 자동으로 정지 처리
        """
        current_time = self.get_clock().now()
        
        # 타임아웃 체크: 마지막 메시지 수신으로부터 500ms 이상 경과했는지 확인
        if self.last_msg_time is not None:
            time_since_last_msg = (current_time - self.last_msg_time).nanoseconds / 1e9
            if time_since_last_msg > COMMAND_TIMEOUT:
                # 500ms 이상 경과하면 플래그를 False로 설정하여 발행 중단
                self.error_twist_msg_received = False
                # MoveIt Servo의 incoming_command_timeout(100ms)이 자동으로 정지 처리하므로
                # 명시적 정지 명령 발행 불필요
                return
        
        # 오차벡터 메시지가 수신되었다면 그것을 퍼블리시
        if self.error_twist_msg_received:
            # 타임스탬프 최신화
            self.error_twist_msg.header.stamp = current_time.to_msg()
            self.error_twist_msg.header.frame_id = BASE_FRAME_ID
            
            # MoveIt Servo 실패 감지 및 다중 자코비안 계산
            processed_twist, joint_jog_msg = self.compute_best_jacobian_solution(self.error_twist_msg)
            
            # 조인트 속도 명령이 있으면 그것을 사용 (MoveIt Servo 실패 시)
            if joint_jog_msg is not None:
                self.joint_vel_publisher.publish(joint_jog_msg)
                # 카테시안 명령 발행 시간 기록하지 않음 (조인트 명령 사용 중이므로)
                return  # 조인트 속도 명령 사용, 카테시안 명령은 발행하지 않음
            
            # 카테시안 속도 명령 사용 (정상 상태)
            if processed_twist is None:
                return  # 처리 실패
            
            # P 게인 적용 (원본 메시지를 복사하여 사용하여 원본 값 유지)
            output_msg = TwistStamped()
            output_msg.header = processed_twist.header
            output_msg.twist = processed_twist.twist
            
            # P 게인 적용 및 스케일링
            # MoveIt Servo는 unitless [-1:1] 범위를 사용하므로 이 범위로 제한
            def apply_control(value, threshold, gain, max_val):
                """오차값에 게인 적용 및 [-max_val, max_val] 범위로 제한"""
                if abs(value) < threshold:
                    return 0.0 
                # P 게인 적용
                scaled = gain * value
                # [-max_val, max_val] 범위로 제한.
                return max(-max_val, min(max_val, scaled))
            
            # 선형 속도 적용
            output_msg.twist.linear.x = apply_control(
                output_msg.twist.linear.x, Error_Threshold, P_gain, Max_Command_Value
            )
            output_msg.twist.linear.y = apply_control(
                output_msg.twist.linear.y, Error_Threshold, P_gain, Max_Command_Value
            )
            output_msg.twist.linear.z = apply_control(
                output_msg.twist.linear.z, Error_Threshold, P_gain, Max_Command_Value
            )
            
            # 각속도 적용
            output_msg.twist.angular.x = apply_control(
                output_msg.twist.angular.x, Error_Threshold, P_gain, Max_Command_Value
            )
            output_msg.twist.angular.y = apply_control(
                output_msg.twist.angular.y, Error_Threshold, P_gain, Max_Command_Value
            )
            output_msg.twist.angular.z = apply_control(
                output_msg.twist.angular.z, Error_Threshold, P_gain, Max_Command_Value
            )
            
            # servo 노드에 퍼블리시 (명령이 있을 때만)
            # yaml에서 low_latency_mode가 true면 즉시 처리됨
            self.cartes_vel_publisher.publish(output_msg)
            # MoveIt Servo 응답 감지를 위해 명령 발행 시간 기록
            self.last_cartesian_command_time = self.get_clock().now()
            self.servo_response_received = False  # 응답 대기 플래그 리셋
            # 플래그를 False로 설정하지 않음 - 오차벡터가 계속 오면 계속 발행
            # 타임아웃 체크에서 500ms 이상 경과했을 때만 플래그를 False로 설정
        

def main(args=None):
    rclpy.init(args=args)
    test_node = TestNode()
    try:
        rclpy.spin(test_node)
    except KeyboardInterrupt:
        test_node.get_logger().info("종료 중...")
    finally:
        # 정상적인 종료를 위해 MoveIt Servo를 명시적으로 중지
        test_node.stop_servo()
        test_node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

