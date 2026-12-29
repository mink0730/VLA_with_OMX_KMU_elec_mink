#!/usr/bin/env python3
"""
Fast IK Node - SR Jacobian 기반 직접 조인트 속도 계산

kinematics.cpp의 SolverUsingCRAndSRJacobian::inverseSolverUsingSRJacobian() 
알고리즘을 정확히 동일하게 Python으로 구현
        """

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.action import ActionClient
from geometry_msgs.msg import TwistStamped
from control_msgs.msg import GripperCommand
from control_msgs.action import GripperCommand as GripperCommandAction
from std_msgs.msg import Header
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from sensor_msgs.msg import JointState
import numpy as np
import math

# 토픽 설정
JOINT_TRAJECTORY_TOPIC = "/arm_controller/joint_trajectory"
GRIPPER_CMD_TOPIC = "/gripper_cmd"  # 그리퍼 명령 입력 토픽
JOINT_STATE_TOPIC = "/joint_states"  # 현재 조인트 상태 구독
BASE_FRAME_ID = "world"
GRIPPER_ACTION_NAME = "gripper_controller/gripper_cmd"
ARM_CTRL_TIMER_PERIOD = 0.01  # 100Hz
P_gain = 1.5  # 증가: 1.5 -> 3.0 (더 빠른 반응)
Max_Joint_Velocity = 5.0  # [rad/s] 증가: 3.0 -> 5.0 (더 빠른 속도 허용)
COMMAND_TIMEOUT = 0.5  # [s]

# SR Jacobian 파라미터 (kinematics.cpp 284-445와 동일)
SR_PARAM = 0.002  # param
WN_POS = 1.0 / 0.3  # wn_pos (위치 가중치)
WN_ANG = 1.0 / (2 * math.pi)  # wn_ang (각도 가중치)
# 게인 증가를 위해 가중치도 조정 가능 (더 높은 값 = 더 빠른 반응)

# 조인트 이름
JOINT_NAMES = ["joint1", "joint2", "joint3", "joint4"]

# Open Manipulator X 링크 파라미터 (URDF 기반)
JOINT_SPECS = [
    {'origin': np.array([0.012, 0.0, 0.017]), 'axis': np.array([0.0, 0.0, 1.0])},   # joint1 (z)
    {'origin': np.array([0.0, 0.0, 0.0595]), 'axis': np.array([0.0, 1.0, 0.0])},    # joint2 (y)
    {'origin': np.array([0.024, 0.0, 0.128]), 'axis': np.array([0.0, 1.0, 0.0])},   # joint3 (y)
    {'origin': np.array([0.124, 0.0, 0.0]), 'axis': np.array([0.0, 1.0, 0.0])},     # joint4 (y)
]
END_EFFECTOR_OFFSET = np.array([0.126, 0.0, 0.0])

class FastIKNode(Node):
    """SR Jacobian 기반 직접 조인트 속도 계산 노드"""

    def __init__(self):
        super().__init__('fast_ik_node')
        qos_profile = QoSProfile(depth=10)

        # 구독자/발행자 생성
        self.error_vector_subscriber = self.create_subscription(
            TwistStamped, "/error_vector", self.error_vector_callback, qos_profile
        )

        # 조인트 상태 구독자 생성 (현재 조인트 위치 추적)
        self.joint_state_subscriber = self.create_subscription(
            JointState, JOINT_STATE_TOPIC, self.joint_state_callback, qos_profile
        )

        # 조인트 궤적 발행 Publisher 생성
        self.joint_trajectory_publisher = self.create_publisher(
            JointTrajectory, JOINT_TRAJECTORY_TOPIC, qos_profile
        )
        
        # 그리퍼 명령 구독자 생성
        self.gripper_cmd_subscriber = self.create_subscription(
            GripperCommand, GRIPPER_CMD_TOPIC, self.gripper_cmd_callback, qos_profile
        )
        
        # 그리퍼 액션 클라이언트 생성
        self.gripper_action_client = ActionClient(
            self, GripperCommandAction, GRIPPER_ACTION_NAME
        )
        
        # 상태 변수
        self.error_twist_msg = TwistStamped()
        self.error_twist_msg.header = Header()
        self.error_twist_msg.header.frame_id = BASE_FRAME_ID
        self.error_twist_msg_received = False
        self.last_msg_time = None
        
        # 현재 조인트 상태
        self.current_joint_positions = np.zeros(len(JOINT_NAMES))
        self.joint_state_received = False
        
        # 목표 위치 (오차벡터가 설정한 목표)
        self.target_pos = None
        self.target_rot_rpy = None
        self.target_set = False
        
        # 10ms마다 조인트 속도 계산 및 발행하는 타이머 생성
        self.timer = self.create_timer(ARM_CTRL_TIMER_PERIOD, self.compute_and_publish_joint_velocity)
        
        self.get_logger().info(f"Fast IK Node initialized. Publishing {JOINT_TRAJECTORY_TOPIC}")
        self.get_logger().info("Using SR Jacobian algorithm (exact implementation)")
    
    def joint_state_callback(self, msg: JointState):
        """조인트 상태 콜백 - 현재 조인트 위치 업데이트"""
        try:
            # 조인트 이름에 해당하는 위치 찾기
            for i, joint_name in enumerate(JOINT_NAMES):
                if joint_name in msg.name:
                    idx = msg.name.index(joint_name)
                    self.current_joint_positions[i] = msg.position[idx]
            self.joint_state_received = True
        except Exception as e:
            self.get_logger().error(f"조인트 상태 처리 오류: {e}")

    def error_vector_callback(self, msg):
        """오차벡터 입력 콜백 - TwistStamped 메시지를 받아서 목표 위치 업데이트"""
        if not self.joint_state_received:
            return
        
        frame_id = msg.header.frame_id.strip() if msg.header and msg.header.frame_id else BASE_FRAME_ID
        
        # 현재 위치/방향 계산
        current_pos, current_rot_rpy, current_rot_matrix = self.forward_kinematics(self.current_joint_positions)
        
        # 오차벡터 (명령 프레임 기준)
        error_pos_cmd = np.array([
            msg.twist.linear.x,
            msg.twist.linear.y,
            msg.twist.linear.z
        ])
        error_rot = np.array([
            msg.twist.angular.x,
            msg.twist.angular.y,
            msg.twist.angular.z
        ])
        
        if frame_id in ("", BASE_FRAME_ID, "world"):
            # 이미 world 기준
            error_pos_world = error_pos_cmd
        else:
            # end-effector 로컬 좌표 등 → 월드로 변환
            error_pos_world = current_rot_matrix @ error_pos_cmd
        
        # 목표 위치/방향 = 현재 + 오차
        self.target_pos = current_pos + error_pos_world
        self.target_rot_rpy = current_rot_rpy + error_rot
        self.target_set = True
        
        self.error_twist_msg = msg
        self.error_twist_msg.header.stamp = self.get_clock().now().to_msg()
        self.error_twist_msg.header.frame_id = frame_id
        self.error_twist_msg_received = True
        self.last_msg_time = self.get_clock().now()
        
        self.get_logger().debug(
            f"목표 위치 설정 (frame={frame_id}): "
            f"현재=({current_pos[0]:.4f}, {current_pos[1]:.4f}, {current_pos[2]:.4f}), "
            f"목표=({self.target_pos[0]:.4f}, {self.target_pos[1]:.4f}, {self.target_pos[2]:.4f}), "
            f"오차벡터=({error_pos_cmd[0]:.4f}, {error_pos_cmd[1]:.4f}, {error_pos_cmd[2]:.4f})"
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
            self.get_logger().warn(f"그리퍼 액션서버 '{GRIPPER_ACTION_NAME}' 사용 불가능")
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
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.gripper_result_callback)
    
    def gripper_result_callback(self, future):
        """그리퍼 액션 결과 콜백"""
        try:
            result = future.result().result
            self.get_logger().info(f"Gripper action completed: position={result.position:.4f}")
        except Exception as e:
            self.get_logger().error(f"그리퍼 액션 결과 오류: {e}")

    def translation_matrix(self, xyz):
        T = np.eye(4)
        T[0:3, 3] = xyz
        return T

    def rotation_matrix_from_axis(self, axis, angle):
        axis = axis / np.linalg.norm(axis)
        x, y, z = axis
        c = math.cos(angle)
        s = math.sin(angle)
        C = 1 - c
        R = np.array([
            [c + x*x*C, x*y*C - z*s, x*z*C + y*s],
            [y*x*C + z*s, c + y*y*C, y*z*C - x*s],
            [z*x*C - y*s, z*y*C + x*s, c + z*z*C]
        ])
        return R

    def rotation_matrix_to_rpy(self, R):
        # ZYX order
        yaw = math.atan2(R[1, 0], R[0, 0])
        pitch = math.atan2(-R[2, 0], math.sqrt(R[2, 1] ** 2 + R[2, 2] ** 2))
        roll = math.atan2(R[2, 1], R[2, 2])
        return np.array([roll, pitch, yaw])

    def compute_chain(self, joint_angles):
        T = np.eye(4)
        joint_positions = []
        joint_axes = []

        for idx, angle in enumerate(joint_angles):
            spec = JOINT_SPECS[idx]
            # translate to joint origin
            T = T @ self.translation_matrix(spec['origin'])
            joint_positions.append(T[0:3, 3].copy())

            # axis in world (before rotation)
            axis_world = T[0:3, 0:3] @ spec['axis']
            axis_world = axis_world / np.linalg.norm(axis_world)
            joint_axes.append(axis_world)

            # rotate about axis by joint angle
            R = self.rotation_matrix_from_axis(spec['axis'], angle)
            R4 = np.eye(4)
            R4[0:3, 0:3] = R
            T = T @ R4

        tool_T = T @ self.translation_matrix(END_EFFECTOR_OFFSET)
        tool_position = tool_T[0:3, 3]
        tool_rot_matrix = tool_T[0:3, 0:3]

        return joint_positions, joint_axes, tool_position, tool_rot_matrix

    def forward_kinematics(self, joint_angles):
        """
        Forward Kinematics 계산 (kinematics.cpp의 forwardSolverUsingChainRule과 동일한 로직)
        
        Args:
            joint_angles: [q1, q2, q3, q4] 조인트 각도 (rad)
        
        Returns:
            end_effector_pos: [x, y, z] end-effector 위치 (m)
            end_effector_rot_rpy: [roll, pitch, yaw] end-effector 방향 (rad)
            end_effector_rot_matrix: 3x3 회전 행렬 (월드 좌표계)
        """
        joint_positions, _, tool_position, tool_rot_matrix = self.compute_chain(joint_angles)
        end_effector_rot_rpy = self.rotation_matrix_to_rpy(tool_rot_matrix)
        return tool_position, end_effector_rot_rpy, tool_rot_matrix

    def get_joint_positions_and_axes(self, joint_angles):
        """
        각 조인트의 위치와 축을 계산 (kinematics.cpp의 jacobian() 함수와 동일한 로직)
        
        Returns:
            joint_positions: 각 조인트의 위치 리스트 [pos1, pos2, pos3, pos4]
            joint_axes: 각 조인트의 축 (world frame) 리스트 [axis1, axis2, axis3, axis4]
            tool_position: end-effector 위치
        """
        joint_positions, joint_axes, tool_position, _ = self.compute_chain(joint_angles)
        return joint_positions, joint_axes, tool_position

    def skew_symmetric_matrix(self, v):
        """
        Skew-symmetric matrix 계산 (kinematics.cpp의 math::skewSymmetricMatrix와 동일)
        
        Args:
            v: [vx, vy, vz] 벡터
        
        Returns:
            3x3 skew-symmetric matrix
        """
        return np.array([
            [0.0,  -v[2],  v[1]],
            [v[2],  0.0,  -v[0]],
            [-v[1], v[0],  0.0]
        ])

    def jacobian(self, joint_angles):
        """
        Jacobian 행렬 계산 (kinematics.cpp의 jacobian() 함수와 정확히 동일한 알고리즘)
        
        Args:
            joint_angles: [q1, q2, q3, q4] 조인트 각도
        
        Returns:
            (6, 4) 크기의 Jacobian 행렬
        """
        joint_positions, joint_axes, tool_position = self.get_joint_positions_and_axes(joint_angles)
        
        jacobian = np.zeros((6, 4))
        
        for i in range(4):
            joint_axis = joint_axes[i]
            joint_pos = joint_positions[i]
            
            # position_changed = skewSymmetric(joint_axis) × (tool_position - joint_position)
            # kinematics.cpp line 57-58
            position_changed = self.skew_symmetric_matrix(joint_axis) @ (tool_position - joint_pos)
            
            # orientation_changed = joint_axis
            # kinematics.cpp line 59
            orientation_changed = joint_axis
            
            # pose_changed = [position_changed; orientation_changed]
            # kinematics.cpp line 61-66
            pose_changed = np.concatenate([position_changed, orientation_changed])
            
            # jacobian.col(index) = pose_changed
            # kinematics.cpp line 68
            jacobian[:, i] = pose_changed
        
        return jacobian

    def compute_sr_joint_velocity(self, pose_error):
        """
        SR Jacobian을 사용하여 pose error를 조인트 속도로 변환
        kinematics.cpp의 inverseSolverUsingSRJacobian() 로직을 정확히 동일하게 구현
        
        Args:
            pose_error: (6,) 크기의 numpy array [dx, dy, dz, droll, dpitch, dyaw]
                       목표 위치/방향 - 현재 위치/방향
        
        Returns:
            joint_velocity: (4,) 크기의 numpy array
        """
        try:
            # Jacobian 계산 (kinematics.cpp line 367)
            jacobian = self.jacobian(self.current_joint_positions)
            
            if jacobian is None:
                self.get_logger().warn("Jacobian 계산 실패")
                return None
            
            n_joints = 4
            
            # 가중치 행렬 We 구성 (kinematics.cpp line 302-308)
            We = np.zeros((6, 6))
            We[0:3, 0:3] = np.eye(3) * WN_POS
            We[3:6, 3:6] = np.eye(3) * WN_ANG
            
            # 가중치 행렬 Wn (kinematics.cpp line 310)
            Wn = np.eye(n_joints)
            
            # Ek 계산: pose error의 가중치된 크기 (kinematics.cpp line 330)
            # Ek = pose_changed^T * We * pose_changed
            Ek = pose_error.T @ We @ pose_error
            
            # lambda 계산 (kinematics.cpp line 368)
            # lambda = Ek + param
            lambda_val = Ek + SR_PARAM
            
            # SR Jacobian 계산 (kinematics.cpp line 370)
            # sr_jacobian = (J^T * We * J) + (lambda * Wn)
            sr_jacobian = (jacobian.T @ We @ jacobian) + (lambda_val * Wn)
            
            # gerr 계산 (kinematics.cpp line 371)
            # gerr = J^T * We * pose_changed
            gerr = jacobian.T @ We @ pose_error
            
            # 조인트 속도 계산 (kinematics.cpp line 373-374)
            # dq = (SR Jacobian)^(-1) * gerr
            try:
                joint_velocity = np.linalg.solve(sr_jacobian, gerr)
            except np.linalg.LinAlgError:
                # 특이점 근처에서 pseudo-inverse 사용
                self.get_logger().debug("특이점 근처 - pseudo-inverse 사용")
                joint_velocity = np.linalg.pinv(sr_jacobian) @ gerr
            
            # 디버깅: 계산된 속도 확인
            self.get_logger().debug(
                f"조인트 속도 계산: {joint_velocity}, "
                f"pose_error: {pose_error}, "
                f"Ek: {Ek:.6f}, lambda: {lambda_val:.6f}"
            )
            
            return joint_velocity
            
        except Exception as e:
            self.get_logger().error(f"SR Jacobian 계산 오류: {e}")
            import traceback
            self.get_logger().error(traceback.format_exc())
            return None

    def compute_and_publish_joint_velocity(self):
        """
        오차벡터를 받아서 SR Jacobian으로 조인트 속도를 계산하고 발행
        
        로직:
        1. 현재 end-effector 위치/방향 계산 (Forward Kinematics)
        2. 오차벡터를 더해서 목표 위치/방향 계산
        3. pose_error = 목표 - 현재
        4. SR Jacobian으로 pose_error를 줄이는 조인트 속도 계산
        """
        current_time = self.get_clock().now()
        
        # 타임아웃 체크
        if self.last_msg_time is not None:
            time_since_last_msg = (current_time - self.last_msg_time).nanoseconds / 1e9
            if time_since_last_msg > COMMAND_TIMEOUT:
                self.error_twist_msg_received = False
                self.target_set = False
                return
        
        # 조인트 상태나 오차벡터가 없으면 정지 명령 발행
        if not self.joint_state_received:
            return
        
        if not self.error_twist_msg_received:
            # 명령이 없으면 아무 것도 보내지 않고 컨트롤러가 마지막 목표를 유지하도록 둠
            return
        
        try:
            # 목표가 설정되지 않았으면 아무 것도 하지 않음
            if not self.target_set:
                return
            
            # 1. 현재 end-effector 위치/방향 계산 (Forward Kinematics)
            current_pos, current_rot_rpy, _ = self.forward_kinematics(self.current_joint_positions)
            
            # 2. pose_error 계산 (목표 - 현재)
            pos_error = self.target_pos - current_pos
            rot_error = self.target_rot_rpy - current_rot_rpy
            pose_error = np.concatenate([pos_error, rot_error])
            
            # 오차가 거의 0이면 목표 도달
            if np.linalg.norm(pose_error) < 1e-4:
                self.target_set = False  # 목표 도달, 다음 명령 대기
                return
            
            # 3. SR Jacobian으로 조인트 속도 계산 (pose_error를 직접 사용)
            joint_velocity = self.compute_sr_joint_velocity(pose_error)
            
            # 4. P 게인 적용 (조인트 속도에 적용)
            if joint_velocity is not None:
                joint_velocity = joint_velocity * P_gain
            
            if joint_velocity is not None:
                # 속도 제한
                joint_velocity = np.clip(joint_velocity, -Max_Joint_Velocity, Max_Joint_Velocity)
                
                # 계산된 속도가 거의 0이면 아무 것도 보내지 않음
                if np.linalg.norm(joint_velocity) < 1e-6:
                    return
                else:
                    self.publish_joint_trajectory(joint_velocity)
            else:
                self.get_logger().warn("조인트 속도 계산 실패 - 명령 생략")
                
        except Exception as e:
            self.get_logger().error(f"조인트 속도 계산 및 발행 오류: {e}")
            import traceback
            self.get_logger().error(traceback.format_exc())

    def publish_joint_trajectory(self, joint_velocity):
        """조인트 속도를 JointTrajectory 메시지로 변환하여 발행"""
        # 목표 시간: 200ms 후의 위치 계산 (더 큰 변화로 controller가 인식)
        target_time = 0.2  # 200ms
        target_positions = self.current_joint_positions + joint_velocity * target_time
        
        traj_msg = JointTrajectory()
        traj_msg.header = Header()
        # header.stamp를 0으로 설정 (ROS2에서 0은 "now/즉시" 의미)
        # 현재 시간으로 설정하면 메시지 처리 지연으로 과거가 되어 에러 발생
        traj_msg.header.stamp.sec = 0
        traj_msg.header.stamp.nanosec = 0
        traj_msg.header.frame_id = BASE_FRAME_ID
        traj_msg.joint_names = JOINT_NAMES
        
        point = JointTrajectoryPoint()
        # controller는 position 인터페이스를 사용하므로 positions 필수
        # 200ms 후의 목표 위치 설정 (더 큰 변화로 controller가 인식)
        point.positions = target_positions.tolist()
        # velocities는 allow_integration_in_goal_trajectories=true이므로 사용 가능
        point.velocities = joint_velocity.tolist()
        # time_from_start: 50ms로 설정 (작은 양수)
        # 0으로 설정하면 controller가 무시할 수 있으므로 작은 양수 사용
        point.time_from_start.sec = 0
        point.time_from_start.nanosec = int(0.05 * 1e9)  # 50ms
        
        traj_msg.points = [point]
        self.joint_trajectory_publisher.publish(traj_msg)
        
        # 디버깅: 발행된 메시지 상세 정보 (1초에 한 번만)
        if hasattr(self, '_last_debug_time'):
            if (self.get_clock().now() - self._last_debug_time).nanoseconds > 1e9:
                position_diff = target_positions - self.current_joint_positions
                self.get_logger().info(
                    f"[JointTrajectory 발행] "
                    f"속도: {[f'{v:.4f}' for v in joint_velocity]}, "
                    f"현재위치: {[f'{p:.4f}' for p in self.current_joint_positions]}, "
                    f"목표위치: {[f'{p:.4f}' for p in target_positions]}, "
                    f"위치변화: {[f'{d:.4f}' for d in position_diff]}, "
                    f"time_from_start: {0.05*1000:.0f}ms"
                )
                self._last_debug_time = self.get_clock().now()
        else:
            self._last_debug_time = self.get_clock().now()

def main(args=None):
    rclpy.init(args=args)
    fast_ik_node = FastIKNode()
    try:
        rclpy.spin(fast_ik_node)
    except KeyboardInterrupt:
        fast_ik_node.get_logger().info("종료 중...")
    finally:
        fast_ik_node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
