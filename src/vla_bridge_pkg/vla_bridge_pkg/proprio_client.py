#!/usr/bin/env python3
"""
현재 로봇 메니퓰레이터의 조인트 각도(joint1~4)와 그리퍼 조인트 위치를
WebSocket으로 원격 서버에 실시간 전송하는 proprio 클라이언트

[주요 특징]
----------
- move_group 불필요: /joint_states 만 있으면 동작
- multi_IKuse.py 등 다른 제어 노드와 동시에 사용 가능
- Open Manipulator X 전용: joint1~4 + gripper_left_joint를 사용

사용 예:
    # 원격 서버 사용
    ros2 run vla_bridge_pkg proprio_client --server ws://<SERVER_IP>:8766 --rate 20
    
    # 로컬 테스트 (로컬 서버 주소: ws://localhost:8766 또는 ws://127.0.0.1:8766)
    ros2 run vla_bridge_pkg proprio_client --server ws://localhost:8766 --rate 20
"""
import argparse
import asyncio
import json
import os
import time
from typing import Optional
import threading

import rclpy
from rclpy.node import Node
import websockets
from sensor_msgs.msg import JointState
from rclpy.executors import SingleThreadedExecutor


DEFAULT_RATE_HZ = 5  # 전송 주기 [Hz]

JOINT_NAMES = ["joint1", "joint2", "joint3", "joint4"]
GRIPPER_JOINT_NAME = "gripper_left_joint"  # MoveIt 설정 기준 그리퍼 조인트 이름


class ProprioClient(Node):
    """
    - 최신 JointState를 사용해 joint1~4 + gripper_left_joint 값을 읽어옴
    - 지정 주기로 WebSocket 서버에 JSON 배열([q1, q2, q3, q4, gripper_pos]) 전송
    """
    def __init__(self, server_url: str, base_frame: str, ee_link: str, rate_hz: int):
        super().__init__("proprio_client")
        self.server_url = server_url
        self.base_frame = base_frame
        self.ee_link = ee_link
        self.rate_hz = max(1, int(rate_hz))

        # FK 준비 (직접 계산 사용, move_group 불필요)
        self.latest_joint_state: Optional[JointState] = None
        self.joint_state_sub = self.create_subscription(
            JointState, "/joint_states", self._joint_state_cb, 10
        )

        self._running = False

    def _joint_state_cb(self, msg: JointState):
        self.latest_joint_state = msg

    # 이하 메서드들은 proprio(joint+gripper) 계산/전송 로직만 포함

    def get_joint_and_gripper(self) -> Optional[list]:
        """
        최신 JointState에서 joint1~4와 그리퍼 조인트 위치를 읽어 리스트로 반환.
        반환 형식: [q1, q2, q3, q4, gripper_pos]
        """
        if self.latest_joint_state is None:
            self.get_logger().debug("proprio 계산 불가: latest_joint_state 없음")
            return None

        try:
            joint_dict = {
                name: pos
                for name, pos in zip(self.latest_joint_state.name, self.latest_joint_state.position)
            }

            joint_vals = []
            for joint_name in JOINT_NAMES:
                if joint_name not in joint_dict:
                    self.get_logger().warn(f"조인트 {joint_name}를 JointState에서 찾을 수 없습니다")
                    return None
                joint_vals.append(float(joint_dict[joint_name]))

            if GRIPPER_JOINT_NAME not in joint_dict:
                self.get_logger().warn(f"그리퍼 조인트 {GRIPPER_JOINT_NAME}를 JointState에서 찾을 수 없습니다")
                return None

            gripper_pos = float(joint_dict[GRIPPER_JOINT_NAME])
            joint_vals.append(gripper_pos)

            return joint_vals

        except Exception as e:
            self.get_logger().warn(f"proprio 계산 실패: {e}")
            return None

    async def send_proprio(self, websocket, joint_and_gripper: list) -> bool:
        """
        joint1,2,3,4, gripper_pos를 리스트로 직렬화하여 WebSocket 전송
        형식: [q1, q2, q3, q4, gripper_pos]
        """
        try:
            await websocket.send(json.dumps(joint_and_gripper))
            return True
        except Exception as e:
            self.get_logger().error(f"전송 오류: {e}")
            return False

    async def run_async(self):
        """WebSocket 연결 후 주기적으로 proprio(joint1~4 + gripper)를 전송"""
        self.get_logger().info(
            f"서버 연결 시도: {self.server_url} (rate={self.rate_hz}Hz, source=joint+gripper)"
        )
        # JointState 초기 대기 (최대 5초)
        wait_start = time.time()
        while self.latest_joint_state is None and (time.time() - wait_start) < 5.0:
            await asyncio.sleep(0.05)
        if self.latest_joint_state is None:
            self.get_logger().warn("초기 JointState 미수신: /joint_states 퍼블리셔를 확인하세요")
        none_count = 0
        try:
            async with websockets.connect(self.server_url) as websocket:
                self.get_logger().info(f"서버에 연결됨: {self.server_url}")
                self._running = True
                period = 1.0 / float(self.rate_hz)
                while self._running:
                    proprio = self.get_joint_and_gripper()
                    if proprio is not None:
                        await self.send_proprio(websocket, proprio)
                        none_count = 0
                    await asyncio.sleep(period)
                    if proprio is None:
                        none_count += 1
                        # 약 1초 주기로 원인 로그
                        if none_count >= max(1, int(self.rate_hz)):
                            self.get_logger().warn(
                                f"proprio 미전송: joint/gripper 추출 실패 (JointState 수신={self.latest_joint_state is not None})"
                            )
                            none_count = 0
        except websockets.exceptions.ConnectionClosed:
            self.get_logger().warn("서버 연결이 끊어졌습니다.")
        except Exception as e:
            self.get_logger().error(f"오류 발생: {e}")
        finally:
            self._running = False
            self.get_logger().info("전송 루프 종료")

    def stop(self):
        self._running = False


def parse_args():
    parser = argparse.ArgumentParser(description="joint1~4 + gripper 조인트를 WebSocket으로 전송")
    parser.add_argument(
        "--server",
        type=str,
        default=f"ws://{os.environ.get('VLA_SERVER_HOST', 'localhost')}:8766",
        # 로컬 테스트용 서버 주소: ws://localhost:8766 또는 ws://127.0.0.1:8766
        help="WebSocket 서버 주소 (기본값: ws://$VLA_SERVER_HOST:8766)",
    )
    # base-frame, ee-link 인자는 더 이상 사용하지 않지만, 이전 CLI와의 호환성을 위해 남겨둠
    parser.add_argument(
        "--base-frame",
        type=str,
        default="world",
        help="(deprecated) 이전 버전과의 호환성을 위한 인자, 현재는 사용되지 않음",
    )
    parser.add_argument(
        "--ee-link",
        type=str,
        default="end_effector_link",
        help="(deprecated) 이전 버전과의 호환성을 위한 인자, 현재는 사용되지 않음",
    )
    parser.add_argument(
        "--rate",
        type=int,
        default=DEFAULT_RATE_HZ,
        help="전송 주기 [Hz]",
    )
    return parser.parse_args()


def main():
    args = parse_args()
    rclpy.init()
    node = ProprioClient(
        server_url=args.server,
        base_frame=args.base_frame,
        ee_link=args.ee_link,
        rate_hz=args.rate,
    )
    # rclpy 콜백이 동작하도록 Executor를 백그라운드에서 실행
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    try:
        asyncio.run(node.run_async())
    except KeyboardInterrupt:
        node.get_logger().info("종료 중...")
        node.stop()
    finally:
        try:
            executor.shutdown()
        except Exception:
            pass
        try:
            spin_thread.join(timeout=0.5)
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()


