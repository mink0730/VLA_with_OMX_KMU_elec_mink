#!/usr/bin/env python3
"""
Test Node - End-effector 속도 명령을 MoveIt Servo로 전송

[기능]
-------
이 노드는 end-effector의 카테시안 속도 명령(TwistStamped)을 
/servo_node/delta_twist_cmds 토픽으로 발행

MoveIt Servo는 이 명령을 받아서:
1. 자코비안 행렬을 계산하여 조인트 속도로 변환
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
        
        # 터미널에서 /error_vector 토픽으로 TwistStamped 메시지 발행하여 테스트 가능
        
        # 예시 1: X 방향으로 이동 (0.05 m/s)
        ros2 topic pub /error_vector geometry_msgs/msg/TwistStamped "
        {
          header: {frame_id: 'world', stamp: {sec: 0, nanosec: 0}},
          twist: {
            linear: {x: 0.05, y: 0.0, z: 0.0},
            angular: {x: 0.0, y: 0.0, z: 0.0}
          }
        }"
        
        # 예시 2: Y 방향으로 이동 (0.03 m/s)
        ros2 topic pub /error_vector geometry_msgs/msg/TwistStamped "
        {
          header: {frame_id: 'world', stamp: {sec: 0, nanosec: 0}},
          twist: {
            linear: {x: 0.0, y: 0.03, z: 0.0},
            angular: {x: 0.0, y: 0.0, z: 0.0}
          }
        }"
        
        # 예시 3: Z 방향(위)으로 이동 (0.02 m/s)
        ros2 topic pub /error_vector geometry_msgs/msg/TwistStamped "
        {
          header: {frame_id: 'world', stamp: {sec: 0, nanosec: 0}},
          twist: {
            linear: {x: 0.0, y: 0.0, z: 0.02},
            angular: {x: 0.0, y: 0.0, z: 0.0}
          }
        }"
        
        # 예시 5: X, Y 방향 동시 이동 (대각선 이동)
        ros2 topic pub /error_vector geometry_msgs/msg/TwistStamped "
        {
          header: {frame_id: 'world', stamp: {sec: 0, nanosec: 0}},
          twist: {
            linear: {x: 0.04, y: 0.04, z: 0.0},
            angular: {x: 0.0, y: 0.0, z: 0.0}
          }
        }"
        
        # 예시 6: 정지 명령 (모든 속도 0)
        ros2 topic pub /error_vector geometry_msgs/msg/TwistStamped "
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
from control_msgs.msg import GripperCommand
from control_msgs.action import GripperCommand as GripperCommandAction
from std_msgs.msg import Header
from std_srvs.srv import Trigger  # MoveIt Servo 시작/중지 서비스 호출 용도



# 토픽 설정
ARM_CMD_TOPIC = "/servo_node/delta_twist_cmds"
GRIPPER_CMD_TOPIC = "/gripper_cmd"  # 그리퍼 명령 입력 토픽
BASE_FRAME_ID = "world"  # MoveIt Servo 설정은 "world"
GRIPPER_ACTION_NAME = "gripper_controller/gripper_cmd"  # 그리퍼 액션 서버 이름
ARM_CTRL_TIMER_PERIOD = 0.01  # 말단 직선 속도 명령 발행 주기 [s] (100Hz, MoveIt Servo의 publish_period와 동일)
Error_Threshold = 0.0001  # [m] - 매우 낮게 설정하여 거의 모든 오차에 반응
P_gain = 1.5 # P 게인 증가 (yaml에서 scale이 증가했으므로 더 빠른 반응)
Max_Command_Value = 1.0  # MoveIt Servo의 최대 unitless 값
COMMAND_TIMEOUT = 0.5  # 오차벡터 미수신 시 타임아웃 [s] (500ms)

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
        


    def publish_cartes_vel_callback(self):
        """
        End-effector 직선 속도 명령 발행 - 오차벡터 구독자가 받은 메시지를 MoveIt Servo 노드에 퍼블리시
        
        동작 방식:
        - 오차벡터가 수신되면 지속적으로 명령 발행 (MoveIt Servo가 동작하려면 필요)
        - 마지막 오차벡터 수신으로부터 500ms 이상 경과하면 발행 중단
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
            
            # P 게인 적용 (원본 메시지를 복사하여 사용하여 원본 값 유지)
            output_msg = TwistStamped()
            output_msg.header = self.error_twist_msg.header
            output_msg.twist = self.error_twist_msg.twist
            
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

