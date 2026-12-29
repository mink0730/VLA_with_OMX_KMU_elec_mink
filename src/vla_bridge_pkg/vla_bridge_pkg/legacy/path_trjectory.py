#!/usr/bin/env python3
"""
DeltaPlannerNode (FK + 델타 적용 + 경로계획)
-------------------------------------------
1. /joint_states 구독 → 현재 조인트 상태 저장
2. /compute_fk 서비스 호출 → 현재 EE 포즈(world) 계산
3. /openvla/delta_twist 구독 → 델타 포즈 받기
4. 현재 EE 포즈 + 델타 = 목표 EE 포즈 계산
5. /plan_kinematic_path 서비스 → 경로 계획 (RobotTrajectory 반환)
"""

import math
from copy import deepcopy

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from geometry_msgs.msg import TwistStamped, PoseStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Header

from moveit_msgs.srv import GetPositionFK, GetMotionPlan
from moveit_msgs.msg import (
    RobotState, Constraints, PositionConstraint, OrientationConstraint,
    BoundingVolume, MotionPlanRequest, WorkspaceParameters, RobotTrajectory
)
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Point
import tf_transformations

# 설정 상수
DELTA_TOPIC = "/openvla/delta_twist"
BASE_FRAME = "world"
EE_LINK = "end_effector_link"
FK_TIMEOUT = 5.0

# 경로계획 상수
GROUP_NAME = "arm"
POS_TOL = 0.02   # [m] 위치 허용 오차 (작은 값이면 샘플링 어려움)
ORI_TOL = 0.1    # [rad] 오리엔테이션 허용 오차
VEL_SCALE = 0.3
ACC_SCALE = 0.3


class DeltaPlannerNode(Node):
    def __init__(self):
        super().__init__("delta_planner_node")
        
        # 조인트 상태 변수 선언
        self.latest_joint_state = None
        
        # 최신 델타 변수 선언
        self.latest_delta = None
        
        # 구독자: 조인트 상태 (Best Effort QoS - 센서 데이터)
        joint_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=50,
        )
        self.joint_sub = self.create_subscription(
            JointState, "/joint_states", self.joint_state_callback, joint_qos
        )
        
        # 구독자: 델타 포즈
        delta_qos = QoSProfile(depth=10)
        self.delta_sub = self.create_subscription(
            TwistStamped, DELTA_TOPIC, self.delta_callback, delta_qos
        )
        
        # 서비스 클라이언트: Forward Kinematics, 경로계획
        self.fk_client = self.create_client(GetPositionFK, "/compute_fk")
        self.plan_client = self.create_client(GetMotionPlan, "/plan_kinematic_path")
        
        self.get_logger().info(f"Delta planner 초기화 완료. base={BASE_FRAME}, ee={EE_LINK}, group={GROUP_NAME}")
    
    def joint_state_callback(self, msg):
        """조인트 상태 수신 콜백"""
        first_received = self.latest_joint_state is None
        # race condition 방지: 복사해서 저장
        self.latest_joint_state = deepcopy(msg)
        
        if first_received:
            self.get_logger().info(f"JointState 수신 시작: {list(msg.name)}")
    
    def delta_callback(self, msg):
        """델타 포즈 수신 콜백"""
        # race condition 방지: 복사해서 저장
        self.latest_delta = deepcopy(msg)
        self.get_logger().info(
            f"델타 수신: pos=({msg.twist.linear.x:.3f},{msg.twist.linear.y:.3f},{msg.twist.linear.z:.3f}), "
            f"rot=({msg.twist.angular.x:.3f},{msg.twist.angular.y:.3f},{msg.twist.angular.z:.3f})"
        )
        
        # 델타 받으면 FK 비동기 호출 (응답은 fk_response_callback에서 처리)
        self.request_fk()
    
    def request_fk(self):
        """FK 서비스를 비동기로 요청 (응답은 fk_response_callback에서 처리)"""
        if self.latest_joint_state is None:
            self.get_logger().warn("JointState 미수신 - FK 불가")
            return
        
        # 서비스 준비 확인
        if not self.fk_client.service_is_ready():
            self.get_logger().warn("/compute_fk 서비스 준비 안됨")
            return
        
        # FK 요청 생성 (race condition 방지: 복사)
        js = deepcopy(self.latest_joint_state)
        
        req = GetPositionFK.Request()
        req.header = Header()
        req.header.frame_id = BASE_FRAME
        req.fk_link_names = [EE_LINK]
        
        # 현재 조인트 상태를 RobotState로 설정
        robot_state = RobotState()
        robot_state.joint_state = js
        req.robot_state = robot_state
        
        # 비동기 서비스 호출 (응답 콜백 사용)
        self.get_logger().info("FK 서비스 호출 중...")
        future = self.fk_client.call_async(req)
        future.add_done_callback(self.fk_response_callback)
    
    def fk_response_callback(self, future):
        """FK 서비스 응답 콜백"""
        try:
            resp = future.result()
            
            # 에러 코드 확인
            if resp.error_code.val != resp.error_code.SUCCESS:
                self.get_logger().warn(f"FK 실패: error_code={resp.error_code.val}")
                return
            
            if len(resp.pose_stamped) == 0:
                self.get_logger().warn("FK 응답에 포즈 없음")
                return
            
            # 현재 EE 포즈 받음
            current_pose = resp.pose_stamped[0]
            self.get_logger().info(
                f"현재 EE 포즈: pos=({current_pose.pose.position.x:.3f},"
                f"{current_pose.pose.position.y:.3f},{current_pose.pose.position.z:.3f})"
            )
            
            # 델타 적용
            self.apply_delta_with_pose(current_pose)
            
        except Exception as e:
            self.get_logger().error(f"FK 호출 실패: {e}")
    
    def apply_delta_with_pose(self, current_pose):
        """현재 EE 포즈에 델타 적용하여 목표 포즈 계산"""
        if self.latest_delta is None:
            self.get_logger().warn("델타 미수신")
            return
        
        # race condition 방지: 델타 복사
        delta = deepcopy(self.latest_delta)
        
        # 2) 목표 포즈 생성 (현재 + 델타)
        target_pose = PoseStamped()
        target_pose.header = Header()
        target_pose.header.frame_id = BASE_FRAME
        target_pose.pose.position.x = current_pose.pose.position.x + delta.twist.linear.x
        target_pose.pose.position.y = current_pose.pose.position.y + delta.twist.linear.y
        target_pose.pose.position.z = current_pose.pose.position.z + delta.twist.linear.z
        
        # 3) 회전 델타 적용 (roll, pitch, yaw → 오일러 델타를 현재 오일러에 더함)
        # 현재 quaternion을 euler로 변환
        current_quat = [
            current_pose.pose.orientation.x,
            current_pose.pose.orientation.y,
            current_pose.pose.orientation.z,
            current_pose.pose.orientation.w,
        ]
        roll, pitch, yaw = tf_transformations.euler_from_quaternion(current_quat)
        
        # 오일러 델타 더하기 (roll=x, pitch=y, yaw=z)
        roll_delta = delta.twist.angular.x
        pitch_delta = delta.twist.angular.y
        yaw_delta = delta.twist.angular.z
        
        new_roll = roll + roll_delta
        new_pitch = pitch + pitch_delta
        new_yaw = yaw + yaw_delta
        
        # 새로운 오일러를 quaternion으로 변환
        new_quat = tf_transformations.quaternion_from_euler(new_roll, new_pitch, new_yaw)
        target_pose.pose.orientation.x = new_quat[0]
        target_pose.pose.orientation.y = new_quat[1]
        target_pose.pose.orientation.z = new_quat[2]
        target_pose.pose.orientation.w = new_quat[3]
        
        # 4) 결과 출력
        self.get_logger().info(
            f"목표 EE 포즈 계산 완료:\n"
            f"  현재: pos=({current_pose.pose.position.x:.3f},{current_pose.pose.position.y:.3f},{current_pose.pose.position.z:.3f})\n"
            f"  델타: pos=({delta.twist.linear.x:.3f},{delta.twist.linear.y:.3f},{delta.twist.linear.z:.3f})\n"
            f"  목표: pos=({target_pose.pose.position.x:.3f},{target_pose.pose.position.y:.3f},{target_pose.pose.position.z:.3f})"
        )
        
        # 5) 경로계획 및 실행
        self.get_logger().info(
            f"목표 포즈 상세: pos=({target_pose.pose.position.x:.4f},{target_pose.pose.position.y:.4f},{target_pose.pose.position.z:.4f}), "
            f"ori=({target_pose.pose.orientation.x:.4f},{target_pose.pose.orientation.y:.4f},{target_pose.pose.orientation.z:.4f},{target_pose.pose.orientation.w:.4f})"
        )
        self.plan_and_execute(target_pose)
    
    def build_goal_constraints(self, target_pose):
        """목표 포즈에 대한 위치 제약 조건 생성 (구 형태로 샘플링 용이하게)"""
        # 위치 제약: 구(sphere) 형태로 샘플링 용이하게 (10cm 반경)
        sphere_radius = 0.1  # 10cm 반경
        
        sphere = SolidPrimitive()
        sphere.type = SolidPrimitive.SPHERE
        sphere.dimensions = [sphere_radius]  # SPHERE는 반경만 필요
        
        bv = BoundingVolume()
        bv.primitives.append(sphere)
        
        # 구의 중심을 목표 포즈 위치로 설정
        from geometry_msgs.msg import Pose
        sphere_pose = Pose()
        sphere_pose.position = target_pose.pose.position
        sphere_pose.orientation.w = 1.0  # 정규화된 quaternion
        bv.primitive_poses.append(sphere_pose)
        
        pc = PositionConstraint()
        pc.header = Header()
        pc.header.frame_id = BASE_FRAME
        pc.link_name = EE_LINK
        pc.target_point_offset.x = 0.0
        pc.target_point_offset.y = 0.0
        pc.target_point_offset.z = 0.0
        pc.constraint_region = bv
        pc.weight = 1.0
        
        constraints = Constraints()
        constraints.position_constraints.append(pc)
        # 오리엔테이션 제약은 제거 (위치만 제약)
        return constraints
    
    def plan_and_execute(self, target_pose):
        """목표 포즈까지의 경로를 계획하고 실행"""
        if self.latest_joint_state is None:
            self.get_logger().warn("JointState 없음으로 계획 불가")
            return
        
        # 서비스 준비 확인
        if not self.plan_client.service_is_ready():
            self.get_logger().warn("/plan_kinematic_path 서비스 준비 안됨")
            return
        
        # 경로계획 요청 생성
        js = deepcopy(self.latest_joint_state)
        
        req = GetMotionPlan.Request()
        mpr = MotionPlanRequest()
        mpr.group_name = GROUP_NAME
        mpr.num_planning_attempts = 3  # 더 많은 시도 허용
        mpr.allowed_planning_time = 5.0  # 계획 시간 증가
        mpr.max_velocity_scaling_factor = VEL_SCALE
        mpr.max_acceleration_scaling_factor = ACC_SCALE
        
        # 시작 상태: 현재 조인트 상태
        mpr.start_state = RobotState(joint_state=js)
        self.get_logger().info(
            f"경로계획 시작 상태: {[f'{n}={p:.3f}' for n, p in zip(js.name, js.position)]}"
        )
        
        # 목표 제약 조건
        mpr.goal_constraints.append(self.build_goal_constraints(target_pose))
        req.motion_plan_request = mpr
        
        # 비동기 경로계획 호출
        self.get_logger().info("경로계획 요청 중...")
        future = self.plan_client.call_async(req)
        future.add_done_callback(self.plan_response_callback)
    
    def plan_response_callback(self, future):
        """경로계획 응답 콜백"""
        try:
            resp = future.result()
            
            # 에러 코드 확인
            if resp.motion_plan_response.error_code.val != resp.motion_plan_response.error_code.SUCCESS:
                self.get_logger().warn(f"계획 실패: error_code={resp.motion_plan_response.error_code.val}")
                return
            
            traj = resp.motion_plan_response.trajectory
            if traj is None or (len(traj.joint_trajectory.points) == 0 and len(traj.multi_dof_joint_trajectory.points) == 0):
                self.get_logger().warn("계획 결과가 비어있음")
                return
            
            self.get_logger().info(f"경로계획 성공: {len(traj.joint_trajectory.points)} 포인트")
            # RobotTrajectory 반환 완료
            
        except Exception as e:
            self.get_logger().error(f"경로계획 호출 실패: {e}")


def main(args=None):
    rclpy.init(args=args)
    node = DeltaPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("종료 중...")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

