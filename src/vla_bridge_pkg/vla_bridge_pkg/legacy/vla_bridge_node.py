#!/usr/bin/env python3
"""
VLA Bridge Node - Inverse Kinematics Bridge
그리퍼 포즈를 받아서 역기구학을 풀고, 조인트 속도를 계산하여 teleport_servo 노드로 전달
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from geometry_msgs.msg import PoseStamped, Pose
from sensor_msgs.msg import JointState
from control_msgs.msg import JointJog, GripperCommand
from std_msgs.msg import Header
import numpy as np
import math

try:
    from moveit_msgs.srv import GetPositionIK
    from moveit_msgs.msg import PositionIKRequest, RobotState
    from trajectory_msgs.msg import JointTrajectoryPoint
    MOVEIT_AVAILABLE = True
except ImportError:
    MOVEIT_AVAILABLE = False
    print("Warning: MoveIt messages not available. IK functionality will be limited.")

# Topic names
TELEPORT_JOINT_TOPIC = "/teleport_servo/joint_cmd"
TELEPORT_GRIPPER_TOPIC = "/teleport_servo/gripper_cmd"
GRIPPER_POSE_TOPIC = "/gripper_pose"
JOINT_STATE_TOPIC = "/joint_states"

# 서비스 이름 확인: ros2 service list | grep compute_ik
IK_SERVICE_NAME = "/compute_ik"  # 기본값 (필요시 "/move_group/compute_ik" 등으로 변경)

ROS_QUEUE_SIZE = 10
BASE_FRAME_ID = "link1"

# Joint names for Open Manipulator X
JOINT_NAMES = ["joint1", "joint2", "joint3", "joint4"]

# Control parameters
VELOCITY_GAIN = 2.0  # 속도 게인 (조인트 오차에 곱해지는 값)
MAX_VELOCITY = 3.0  # 최대 속도 (rad/s)
MIN_VELOCITY_THRESHOLD = 0.01  # 최소 속도 임계값 (이보다 작으면 0으로 설정)

# Open Manipulator X 링크 파라미터 (URDF에서 추출)
# joint1: origin xyz="0.012 0.0 0.017", axis z
# joint2: origin xyz="0.0 0.0 0.0595", axis y
# joint3: origin xyz="0.024 0 0.128", axis y
# joint4: origin xyz="0.124 0.0 0.0", axis y
# end_effector: origin xyz="0.126 0.0 0.0" (link5에서)
LINK_PARAMS = {
    'a1': 0.012,  # joint1 x offset
    'd1': 0.017,  # joint1 z offset
    'a2': 0.0,    # joint2 x offset
    'd2': 0.0595, # joint2 z offset
    'a3': 0.024,  # joint3 x offset
    'd3': 0.128,  # joint3 z offset
    'a4': 0.124,  # joint4 x offset
    'd4': 0.0,    # joint4 z offset
    'a5': 0.126,  # end_effector x offset
    'd5': 0.0     # end_effector z offset
}

# 자코비안 IK 파라미터
IK_MAX_ITERATIONS = 100  # 최대 반복 횟수
IK_CONVERGENCE_THRESHOLD = 0.001  # 수렴 임계값 (m)
IK_STEP_SIZE = 0.1  # 스텝 크기 (0~1 사이)
IK_DAMPING = 0.01  # Damping factor for pseudo-inverse


class InverseKinematicsBridge(Node):
    """역기구학 브리지 노드 - 그리퍼 포즈를 조인트 속도로 변환"""
    
    def __init__(self):
        super().__init__('IK_bridge')
        
        qos_profile = QoSProfile(depth=ROS_QUEUE_SIZE)
        
        # Publishers - teleport_servo 노드로 전달
        self.joint_pub_ = self.create_publisher(
            JointJog, TELEPORT_JOINT_TOPIC, qos_profile
        )
        self.gripper_pub_ = self.create_publisher(
            GripperCommand, TELEPORT_GRIPPER_TOPIC, qos_profile
        )
        
        # Subscribers
        self.gripper_pose_sub_ = self.create_subscription(
            PoseStamped, GRIPPER_POSE_TOPIC, self.gripper_pose_IK_callback, qos_profile
        )
        self.joint_state_sub_ = self.create_subscription(
            JointState, JOINT_STATE_TOPIC, self.joint_state_callback, qos_profile
        )
    
        
        # State variables
        self.current_joint_positions = [0.0] * 4  # 현재 조인트 위치
        self.target_gripper_pose = None  # 목표 그리퍼 포즈
        self.target_gripper_position = None  # 목표 그리퍼 위치
        self.joint_state_received = False
        
        # Timer for periodic control
        self.control_timer = self.create_timer(0.01, self.control_loop)  # 100Hz
        
        self.get_logger().info("IK Bridge node initialized")
        self.get_logger().info(f"Subscribing to: {GRIPPER_POSE_TOPIC}")
        self.get_logger().info(f"Publishing to: {TELEPORT_JOINT_TOPIC}, {TELEPORT_GRIPPER_TOPIC}")
        self.get_logger().info("Using Jacobian-based IK solver (no MoveIt required)")
    
    def forward_kinematics(self, joint_angles):
        """
        Forward Kinematics 계산
        Open Manipulator X의 4-DOF 로봇 팔에 대한 FK
        
        Args:
            joint_angles: [q1, q2, q3, q4] 조인트 각도 (rad)
        
        Returns:
            end_effector_pos: [x, y, z] end-effector 위치 (m)
            end_effector_rot: [roll, pitch, yaw] end-effector 방향 (rad)
        """
        q1, q2, q3, q4 = joint_angles
        
        # Open Manipulator X Forward Kinematics
        # joint1: z축 회전 (base), joint2-4: y축 회전
        
        c1, s1 = math.cos(q1), math.sin(q1)
        c2, s2 = math.cos(q2), math.sin(q2)
        c3, s3 = math.cos(q3), math.sin(q3)
        c4, s4 = math.cos(q4), math.sin(q4)
        
        # 합성 각도
        c23 = math.cos(q2 + q3)
        s23 = math.sin(q2 + q3)
        c234 = math.cos(q2 + q3 + q4)
        s234 = math.sin(q2 + q3 + q4)
        
        # 링크 길이 (URDF에서 추출)
        L1 = LINK_PARAMS['a1']  # 0.012
        D1 = LINK_PARAMS['d1']  # 0.017
        D2 = LINK_PARAMS['d2']  # 0.0595
        L3 = LINK_PARAMS['a3']  # 0.024
        D3 = LINK_PARAMS['d3']  # 0.128
        L4 = LINK_PARAMS['a4']  # 0.124
        L5 = LINK_PARAMS['a5']  # 0.126 (end-effector offset)
        
        # Forward Kinematics 계산
        # Base frame에서 end-effector까지의 변환
        x = c1 * (L1 + L3 * c2 + D3 * s23 + L4 * c234 + L5 * c234)
        y = s1 * (L1 + L3 * c2 + D3 * s23 + L4 * c234 + L5 * c234)
        z = D1 + D2 * c2 - L3 * s2 + D3 * c23 - L4 * s234 - L5 * s234
        
        end_effector_pos = np.array([x, y, z])
        
        # 방향 계산 (간단한 근사)
        yaw = q1
        pitch = q2 + q3 + q4
        roll = 0.0
        
        end_effector_rot = np.array([roll, pitch, yaw])
        
        return end_effector_pos, end_effector_rot
    
    def compute_jacobian(self, joint_angles):
        """
        자코비안 행렬 계산 (수치 미분 사용)
        
        Args:
            joint_angles: [q1, q2, q3, q4] 조인트 각도 (rad)
        
        Returns:
            J: 6x4 자코비안 행렬 (위치 3x4 + 방향 3x4)
        """
        eps = 1e-6  # 수치 미분을 위한 작은 값
        n_joints = len(joint_angles)
        
        # 현재 end-effector 위치와 방향
        pos_current, rot_current = self.forward_kinematics(joint_angles)
        ee_current = np.concatenate([pos_current, rot_current])
        
        # 자코비안 행렬 초기화 (6x4: 위치 3개 + 방향 3개, 조인트 4개)
        J = np.zeros((6, n_joints))
        
        # 각 조인트에 대해 수치 미분
        for i in range(n_joints):
            # 조인트 i에 작은 변화량 추가
            joint_angles_perturbed = joint_angles.copy()
            joint_angles_perturbed[i] += eps
            
            # 변화된 조인트 각도로 FK 계산
            pos_perturbed, rot_perturbed = self.forward_kinematics(joint_angles_perturbed)
            ee_perturbed = np.concatenate([pos_perturbed, rot_perturbed])
            
            # 자코비안 열 계산 (수치 미분)
            J[:, i] = (ee_perturbed - ee_current) / eps
        
        return J
    
    def quaternion_to_euler(self, quat):
        """
        쿼터니언을 오일러 각도로 변환
        
        Args:
            quat: [x, y, z, w] 쿼터니언
        
        Returns:
            [roll, pitch, yaw] 오일러 각도 (rad)
        """
        x, y, z, w = quat
        
        # Roll (x축 회전)
        sinr_cosp = 2 * (w * x + y * z)
        cosr_cosp = 1 - 2 * (x * x + y * y)
        roll = math.atan2(sinr_cosp, cosr_cosp)
        
        # Pitch (y축 회전)
        sinp = 2 * (w * y - z * x)
        if abs(sinp) >= 1:
            pitch = math.copysign(math.pi / 2, sinp)
        else:
            pitch = math.asin(sinp)
        
        # Yaw (z축 회전)
        siny_cosp = 2 * (w * z + x * y)
        cosy_cosp = 1 - 2 * (y * y + z * z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        
        return np.array([roll, pitch, yaw])
    
    def solve_ik_jacobian(self, target_pose: Pose, initial_joint_angles=None):
        """
        자코비안 기반 IK 솔버
        
        Args:
            target_pose: 목표 end-effector 포즈
            initial_joint_angles: 초기 조인트 각도 (None이면 현재 조인트 각도 사용)
        
        Returns:
            target_joint_angles: 목표 조인트 각도 [q1, q2, q3, q4] 또는 None (실패 시)
        """
        if initial_joint_angles is None:
            joint_angles = np.array(self.current_joint_positions.copy())
        else:
            joint_angles = np.array(initial_joint_angles.copy())
        
        # 목표 위치와 방향
        target_pos = np.array([
            target_pose.position.x,
            target_pose.position.y,
            target_pose.position.z
        ])
        
        target_quat = np.array([
            target_pose.orientation.x,
            target_pose.orientation.y,
            target_pose.orientation.z,
            target_pose.orientation.w
        ])
        target_rot = self.quaternion_to_euler(target_quat)
        target_ee = np.concatenate([target_pos, target_rot])
        
        # 반복적 IK 솔버
        for iteration in range(IK_MAX_ITERATIONS):
            # 현재 end-effector 위치와 방향
            current_pos, current_rot = self.forward_kinematics(joint_angles)
            current_ee = np.concatenate([current_pos, current_rot])
            
            # 오차 계산
            error = target_ee - current_ee
            
            # 위치 오차만 사용 (방향은 선택적)
            pos_error = error[:3]
            error_norm = np.linalg.norm(pos_error)
            
            # 수렴 확인
            if error_norm < IK_CONVERGENCE_THRESHOLD:
                self.get_logger().info(
                    f"IK converged after {iteration} iterations. "
                    f"Final error: {error_norm:.6f} m"
                )
                return joint_angles.tolist()
            
            # 자코비안 계산
            J = self.compute_jacobian(joint_angles)
            
            # 위치 자코비안만 사용 (3x4)
            J_pos = J[:3, :]
            
            # Damped Least Squares (DLS) 방법으로 의사역행렬 계산
            # J_pseudo = J^T * (J * J^T + lambda * I)^(-1)
            lambda_damping = IK_DAMPING
            J_JT = J_pos @ J_pos.T
            damping_matrix = lambda_damping * np.eye(3)
            J_pseudo = J_pos.T @ np.linalg.inv(J_JT + damping_matrix)
            
            # 조인트 속도 계산
            delta_joints = J_pseudo @ pos_error
            
            # 스텝 크기 적용
            delta_joints *= IK_STEP_SIZE
            
            # 조인트 각도 업데이트
            joint_angles += delta_joints
            
            # 조인트 한계 확인 (선택사항)
            # joint_limits = [
            #     (-math.pi, math.pi),      # joint1
            #     (-1.5, 1.5),              # joint2
            #     (-1.5, 1.4),              # joint3
            #     (-1.7, 1.97)             # joint4
            # ]
            # for i, (q_min, q_max) in enumerate(joint_limits):
            #     joint_angles[i] = np.clip(joint_angles[i], q_min, q_max)
        
        # 최대 반복 횟수 초과
        self.get_logger().warn(
            f"IK did not converge after {IK_MAX_ITERATIONS} iterations. "
            f"Final error: {error_norm:.6f} m"
        )
        return joint_angles.tolist()  # 최선의 결과 반환
    
    def joint_state_callback(self, msg: JointState):
        """현재 조인트 상태 업데이트"""
        try:
            # Open Manipulator X의 조인트 순서에 맞게 추출
            joint_dict = {name: pos for name, pos in zip(msg.name, msg.position)}
            
            for i, joint_name in enumerate(JOINT_NAMES):
                if joint_name in joint_dict:
                    self.current_joint_positions[i] = joint_dict[joint_name]
                else:
                    self.get_logger().warn(f"Joint {joint_name} not found in joint_state")
            
            self.joint_state_received = True
        except Exception as e:
            self.get_logger().error(f"Error processing joint state: {e}")
    
    def gripper_pose_IK_callback(self, msg: PoseStamped):
        """그리퍼 포즈 수신 및 역기구학 계산"""
        self.target_gripper_pose = msg.pose
        
        # 그리퍼 위치 추출 (예: frame_id나 다른 메타데이터에서 추출 가능)
        # 또는 별도 필드가 있다면 여기서 추출
        gripper_position = None
        
        # 예시: frame_id에 그리퍼 위치 정보가 포함되어 있다면
        # 또는 사용자 정의 메시지 필드가 있다면 여기서 추출
        # 예: gripper_position = float(msg.header.frame_id.split('_')[-1]) if '_' in msg.header.frame_id else None
        
        self.get_logger().info(
            f"Received gripper pose: "
            f"position=({msg.pose.position.x:.3f}, {msg.pose.position.y:.3f}, {msg.pose.position.z:.3f}), "
            f"orientation=({msg.pose.orientation.x:.3f}, {msg.pose.orientation.y:.3f}, "
            f"{msg.pose.orientation.z:.3f}, {msg.pose.orientation.w:.3f})"
        )
        
        # 자코비안 기반 IK 계산 (MoveIt 불필요)
        if not self.joint_state_received:
            self.get_logger().warn("Joint state not received yet. Cannot compute IK.")
            return
        
        # 자코비안 IK 솔버 사용
        target_joint_angles = self.solve_ik_jacobian(msg.pose)
        
        if target_joint_angles is not None:
            # 조인트 속도 계산 및 발행
            self.calculate_and_publish_joint_velocity(target_joint_angles)
            
            # 그리퍼 명령도 함께 발행
            if self.target_gripper_position is not None:
                self.publish_gripper_command(self.target_gripper_position)
            
            self.get_logger().info(
                f"Jacobian IK solved. Target joints: {[f'{x:.3f}' for x in target_joint_angles]}"
            )
        else:
            self.get_logger().warn("Jacobian IK solver failed.")
    
    # MoveIt IK 관련 함수들 (현재 사용하지 않음, 자코비안 IK 사용)
    # def compute_ik_async(self, target_pose: Pose, gripper_position: float = None):
    #     """역기구학 서비스 호출 (비동기)"""
    #     if not MOVEIT_AVAILABLE or not self.ik_client_:
    #         return
    #     
    #     # 그리퍼 위치 저장 (나중에 사용)
    #     self.target_gripper_position = gripper_position
    #     
    #     request = GetPositionIK.Request()
    #     request.ik_request.group_name = "arm"
    #     request.ik_request.ik_link_name = "end_effector_link"
    #     request.ik_request.pose_stamped.header.frame_id = BASE_FRAME_ID
    #     request.ik_request.pose_stamped.header.stamp = self.get_clock().now().to_msg()
    #     request.ik_request.pose_stamped.pose = target_pose
    #     
    #     # 현재 조인트 상태를 시드로 사용
    #     request.ik_request.robot_state.joint_state.name = JOINT_NAMES
    #     request.ik_request.robot_state.joint_state.position = self.current_joint_positions
    #     
    #     future = self.ik_client_.call_async(request)
    #     future.add_done_callback(self.ik_response_callback)
    # 
    # def ik_response_callback(self, future):
    #     """IK 서비스 응답 처리"""
    #     try:
    #         response = future.result()
    #         
    #         if response.error_code.val == response.error_code.SUCCESS:
    #             # IK 성공 - 목표 조인트 위치 추출
    #             # IK 응답에는 여러 조인트가 포함될 수 있으므로, arm 조인트만 필터링
    #             joint_dict = {
    #                 name: pos 
    #                 for name, pos in zip(
    #                     response.solution.joint_state.name,
    #                     response.solution.joint_state.position
    #                 )
    #             }
    #             
    #             # JOINT_NAMES에 해당하는 조인트만 추출 (순서 유지)
    #             target_joint_positions = []
    #             for joint_name in JOINT_NAMES:
    #                 if joint_name in joint_dict:
    #                     target_joint_positions.append(joint_dict[joint_name])
    #                 else:
    #                     self.get_logger().warn(
    #                         f"Joint {joint_name} not found in IK response. "
    #                         f"Available joints: {list(joint_dict.keys())}"
    #                     )
    #                     # 기본값으로 현재 위치 사용
    #                     idx = JOINT_NAMES.index(joint_name)
    #                     target_joint_positions.append(self.current_joint_positions[idx])
    #             
    #             # 조인트 속도 계산
    #             self.calculate_and_publish_joint_velocity(target_joint_positions)
    #             
    #             # 그리퍼 명령도 함께 발행
    #             if self.target_gripper_position is not None:
    #                 self.publish_gripper_command(self.target_gripper_position)
    #             
    #             self.get_logger().info(
    #                 f"IK solved successfully. Target joints: {[f'{x:.3f}' for x in target_joint_positions]}"
    #             )
    #         else:
    #             self.get_logger().warn(f"IK failed with error code: {response.error_code.val}")
    #     except Exception as e:
    #         self.get_logger().error(f"Error in IK response: {e}")
    
    def calculate_and_publish_joint_velocity(self, target_joint_positions):
        """목표 조인트 위치로부터 속도 계산 및 발행"""
        if len(target_joint_positions) != len(self.current_joint_positions):
            self.get_logger().error("Joint position size mismatch")
            return
        
        # 조인트 오차 계산
        joint_errors = [
            target - current
            for target, current in zip(target_joint_positions, self.current_joint_positions)
        ]
        
        # 속도 계산 (비례 제어)
        joint_velocities = []
        joint_names_to_publish = []
        
        for i, error in enumerate(joint_errors):
            velocity = error * VELOCITY_GAIN
            
            # 속도 제한
            if abs(velocity) > MAX_VELOCITY:
                velocity = MAX_VELOCITY if velocity > 0 else -MAX_VELOCITY
            
            # 최소 임계값 이하이면 0으로 설정
            if abs(velocity) < MIN_VELOCITY_THRESHOLD:
                velocity = 0.0
            
            if abs(velocity) > 0.0:  # 속도가 0이 아닐 때만 추가
                joint_velocities.append(velocity)
                joint_names_to_publish.append(JOINT_NAMES[i])
        
        # JointJog 메시지 생성 및 발행
        if joint_names_to_publish:
            joint_msg = JointJog()
            joint_msg.header = Header()
            joint_msg.header.stamp = self.get_clock().now().to_msg()
            joint_msg.header.frame_id = BASE_FRAME_ID
            joint_msg.joint_names = joint_names_to_publish
            joint_msg.velocities = joint_velocities
            
            self.joint_pub_.publish(joint_msg)
            
            self.get_logger().debug(
                f"Published joint velocities: {dict(zip(joint_names_to_publish, joint_velocities))}"
            )
    
    def publish_gripper_command(self, position: float, max_effort: float = 100.0):
        """그리퍼 명령 발행"""
        gripper_msg = GripperCommand()
        gripper_msg.position = position
        gripper_msg.max_effort = max_effort
        
        self.gripper_pub_.publish(gripper_msg)
        self.get_logger().info(f"Published gripper command: position={position}, max_effort={max_effort}")
    

    def control_loop(self):
        """주기적 제어 루프 (100Hz)"""
        # 현재는 주기적 작업이 필요하지 않으므로 빈 함수로 유지
        # 필요시 여기에 주기적으로 실행할 작업 추가 가능
        pass


def main(args=None):
    """Main function"""
    rclpy.init(args=args)
    
    ik_bridge = InverseKinematicsBridge()
    
    try:
        rclpy.spin(ik_bridge)
    except KeyboardInterrupt:
        print("\n[INFO] KeyboardInterrupt received. Shutting down...")
    finally:
        ik_bridge.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()


"""
[IK 테스트를 위한 예시 실행 코드]
=====================================
0.로봇 연결 
   ros2 launch open_manipulator_x_bringup hardware.launch.py port_name:=/dev/ttyACM0

1. 필수 노드 실행 (터미널 1)
   ros2 launch open_manipulator_x_moveit_config servo.launch.py

2. Teleport Servo 노드 실행 (터미널 2)
   ros2 run open_manipulator_x_moveit_config open_manipulator_x_run

3. IK Bridge 노드 실행 (터미널 3)
   ros2 run vla_bridge_pkg vla_bridge_node

4. IK 테스트 - 그리퍼 포즈 발행 (터미널 4)
   
   # 예시 1: 기본 위치 (x=0.163, y=0.0, z=0.2)
   ros2 topic pub /gripper_pose geometry_msgs/msg/PoseStamped "
   {
     header: {frame_id: 'link1', stamp: {sec: 0, nanosec: 0}},
     pose: {
       position: {x: 0.163, y: 0.0, z: 0.2},
       orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
     }
   }"
   
   # 예시 2: 오른쪽으로 이동 (x=0.163, y=0.1, z=0.2)
   ros2 topic pub /gripper_pose geometry_msgs/msg/PoseStamped "
   {
     header: {frame_id: 'link1', stamp: {sec: 0, nanosec: 0}},
     pose: {
       position: {x: 0.163, y: 0.1, z: 0.2},
       orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
     }
   }"
   
   # 예시 3: 위로 이동 (x=0.163, y: 0.0, z: 0.25)
   ros2 topic pub /gripper_pose geometry_msgs/msg/PoseStamped "
   {
     header: {frame_id: 'link1', stamp: {sec: 0, nanosec: 0}},
     pose: {
       position: {x: 0.163, y: 0.0, z: 0.25},
       orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
     }
   }"
   
   # 예시 4: 앞으로 이동 (x=0.2, y: 0.0, z: 0.2)
   ros2 topic pub /gripper_pose geometry_msgs/msg/PoseStamped "
   {
     header: {frame_id: 'link1', stamp: {sec: 0, nanosec: 0}},
     pose: {
       position: {x: 0.2, y: 0.0, z: 0.2},
       orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
     }
   }"

5. 토픽 모니터링
   
   # 조인트 명령 확인
   ros2 topic echo /teleport_servo/joint_cmd
   
   # 그리퍼 명령 확인
   ros2 topic echo /teleport_servo/gripper_cmd
   
   # 조인트 상태 확인
   ros2 topic echo /joint_states

6. IK 서비스 직접 테스트 (선택사항)
   
   ros2 service call /compute_ik moveit_msgs/srv/GetPositionIK "
   {
     ik_request: {
       group_name: 'arm',
       ik_link_name: 'end_effector_link',
       pose_stamped: {
         header: {frame_id: 'link1'},
         pose: {
           position: {x: 0.163, y: 0.0, z: 0.2},
           orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
         }
       },
       robot_state: {
         joint_state: {
           name: ['joint1', 'joint2', 'joint3', 'joint4'],
           position: [0.0, 0.0, 0.0, 0.0]
         }
       }
     }
   }"

7. 문제 해결
   
   - IK 서비스가 없다면:
     ros2 service list | grep compute_ik
     # 서비스 이름이 다를 수 있음 (예: /move_group/compute_ik)
     # 코드의 IK_SERVICE_NAME 상수를 수정
   
   - 조인트 상태가 없다면:
     ros2 topic echo /joint_states
     # robot_state_publisher가 실행 중인지 확인
   
   - 로봇이 움직이지 않는다면:
     ros2 topic echo /servo_node/delta_joint_cmds
     # teleport_servo 노드가 제대로 전달하는지 확인

[오류 해결 가이드]
=====================================

오류: AttributeError: 'InverseKinematicsBridge' object has no attribute 'control_loop'

원인:
  - __init__ 메서드의 82번째 줄에서 self.create_timer(0.01, self.control_loop)를 호출
  - 하지만 control_loop 메서드가 클래스에 정의되지 않아서 발생한 오류
  - Python은 메서드를 호출할 때 해당 메서드가 존재하는지 확인하므로, 정의되지 않은 메서드를 참조하면 AttributeError 발생

해결 방법:
  1. control_loop 메서드를 클래스에 추가 (위 코드에 이미 추가됨)
  2. 또는 타이머가 필요 없다면 __init__에서 타이머 생성 코드를 제거:
     # self.control_timer = self.create_timer(0.01, self.control_loop)  # 주석 처리

오류 2: [WARN] IK service not available, using direct pose control

원인:
  - MoveIt의 IK 서비스(/compute_ik)가 실행되지 않았거나 사용 불가능한 상태
  - move_group 노드가 실행되지 않았을 가능성이 높음
  - 또는 서비스 이름이 다를 수 있음

해결 방법:
  1. move_group 노드 실행 확인:
     ros2 service list | grep compute_ik
     # 서비스가 없다면 move_group 노드가 실행되지 않은 것
     
  2. move_group 노드 실행:
     ros2 launch open_manipulator_x_moveit_config move_group.launch.py
     # 또는 servo.launch.py가 move_group을 포함하는지 확인
     
  3. 서비스 이름 확인 및 수정:
     ros2 service list | grep -i ik
     # 실제 서비스 이름 확인 후 코드의 IK_SERVICE_NAME 상수 수정
     # 예: "/move_group/compute_ik"
     
  4. 대안: MoveIt Servo는 자체적으로 IK를 처리하므로,
     IK 서비스 없이도 작동할 수 있음 (단, 직접 IK 계산은 불가능)

참고:
  - MoveIt Servo 모드에서는 IK 서비스가 필수는 아님
  - Servo는 자체적으로 실시간 IK를 처리함
  - 하지만 명시적으로 IK를 계산하려면 move_group 노드가 필요함
  - 현재 코드는 IK 서비스가 없어도 경고만 출력하고 계속 작동함
"""
