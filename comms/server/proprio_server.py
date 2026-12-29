#!/usr/bin/env python3
"""
원격 서버: WebSocket으로 조인트 + 그리퍼 위치(jointpos)를 받아서 저장

사용법:
    python proprio_server.py --port 8766 --save-dir ./received_jointpos
"""
import argparse
import asyncio
import json
import os
from typing import Dict, Any, List

import websockets

# 실행 중 주고받는 파일(이미지/관절 상태/액션 청크)의 기준 폴더
RUNTIME_DIR = os.path.expanduser(os.environ.get("VLA_RUNTIME_DIR", "~/vla_runtime"))


def validate_legacy_gripper_pose_message(msg: Dict[str, Any]) -> bool:
    """
    수신 JSON 메시지가 기대 포맷을 충족하는지 간단히 검증
    기대 포맷:
    {
      "type": "gripper_pose",
      "timestamp": <float>,
      "pose": {
        "frame_id": <str>,
        "child_frame_id": <str>,
        "position": {"x": <float>, "y": <float>, "z": <float>},
        "orientation": {"x": <float>, "y": <float>, "z": <float>, "w": <float>}
      }
    }
    """
    if not isinstance(msg, dict):
        return False
    if msg.get("type") != "gripper_pose":
        return False
    if "timestamp" not in msg or not isinstance(msg["timestamp"], (int, float)):
        return False
    pose = msg.get("pose")
    if not isinstance(pose, dict):
        return False
    if not isinstance(pose.get("frame_id"), str):
        return False
    if not isinstance(pose.get("child_frame_id"), str):
        return False
    pos = pose.get("position")
    ori = pose.get("orientation")
    if not isinstance(pos, dict) or not isinstance(ori, dict):
        return False
    for k in ("x", "y", "z"):
        if k not in pos or not isinstance(pos[k], (int, float)):
            return False
    for k in ("x", "y", "z", "w"):
        if k not in ori or not isinstance(ori[k], (int, float)):
            return False
    return True


def validate_legacy_gripper_state_message(msg: Dict[str, Any]) -> bool:
    """
    state 배열 포맷 검증:
    {
      "type": "gripper_state",
      "timestamp": <float>,
      "state": [x, y, z, qx, qy, qz, qw]
    }
    """
    if not isinstance(msg, dict):
        return False
    if msg.get("type") != "gripper_state":
        return False
    if "timestamp" not in msg or not isinstance(msg["timestamp"], (int, float)):
        return False
    state = msg.get("state")
    if not isinstance(state, list) or len(state) != 7:
        return False
    for v in state:
        if not isinstance(v, (int, float)):
            return False
    return True


def legacy_pose_to_state_array(pose: Dict[str, Any]) -> List[float]:
    """레거시 pose(JSON 객체) → [x, y, z, qx, qy, qz, qw] 배열 변환"""
    pos = pose["position"]
    ori = pose["orientation"]
    return [pos["x"], pos["y"], pos["z"], ori["x"], ori["y"], ori["z"], ori["w"]]


class JointPosServer:
    def __init__(self, port: int, save_dir: str | None = None, save_jointpos: bool = True):
        self.port = port
        self.save_dir = save_dir
        self.save_jointpos = save_jointpos
        self.filename = "jointpos_state.json"  # 항상 같은 파일명으로 덮어쓰기

        if self.save_dir and self.save_jointpos:
            os.makedirs(self.save_dir, exist_ok=True)
            print(f"JointPos 저장 경로: {self.save_dir}")
            print(f"저장 파일명: {self.filename} (항상 덮어쓰기)")

    def write_jointpos_json(self, jointpos: List[float]) -> str | None:
        """[q1,q2,q3,q4,gripper] 리스트 형식으로 JSON 파일 저장 (덮어쓰기)"""
        if not self.save_jointpos or not self.save_dir:
            return None
        try:
            filepath = os.path.join(self.save_dir, self.filename)
            with open(filepath, "w", encoding="utf-8") as f:
                json.dump(jointpos, f, ensure_ascii=False)
            return filepath
        except Exception as e:
            print(f"[ERROR] Failed to write jointpos: {e}")
            return None


    async def handle_client(self, websocket, path: str):
        """클라이언트 연결 처리"""
        try:
            client_addr = websocket.remote_address
        except:
            client_addr = ("unknown", 0)
        print(f"클라이언트 연결: {client_addr}")

        try:
            async for message in websocket:
                # 텍스트만 처리 (binary는 무시)
                if isinstance(message, (bytes, bytearray)):
                    print(f"[WARN] Binary message ignored from {client_addr} (len={len(message)})")
                    continue
                try:
                    data = json.loads(message)
                except json.JSONDecodeError as e:
                    print(f"[ERROR] JSON decode error from {client_addr}: {e}")
                    continue

                # 수신 포맷 처리: jointpos 배열([q1,q2,q3,q4,gripper]) 또는 레거시 JSON
                jointpos_to_save: List[float] | None = None

                # 1) 5D proprio 배열 [q1, q2, q3, q4, gripper_pos]
                if isinstance(data, list) and len(data) == 5 and all(isinstance(v, (int, float)) for v in data):
                    q1, q2, q3, q4, grip = data
                    jointpos_to_save = data  # 그대로 저장
                    print(
                        f"[JOINTPOS] joints=({q1:.3f}, {q2:.3f}, {q3:.3f}, {q4:.3f}), "
                        f"gripper_pos={grip:.4f}"
                    )

                # 2) 기존 gripper_state / gripper_pose JSON 포맷 (7D 포즈를 state로 변환)
                elif validate_legacy_gripper_state_message(data):
                    x, y, z, qx, qy, qz, qw = data["state"]
                    jointpos_to_save = [x, y, z, qx, qy, qz, qw]
                    print(
                        f"[LEGACY_STATE] pos=({x:.3f}, {y:.3f}, {z:.3f}) "
                        f"ori=({qx:.3f}, {qy:.3f}, {qz:.3f}, {qw:.3f})"
                    )
                elif validate_legacy_gripper_pose_message(data):
                    pose = data["pose"]
                    jointpos_to_save = legacy_pose_to_state_array(pose)
                    pos = pose["position"]
                    ori = pose["orientation"]
                    print(
                        f"[LEGACY_POSE] {pose['frame_id']} -> {pose['child_frame_id']} | "
                        f"pos=({pos['x']:.3f}, {pos['y']:.3f}, {pos['z']:.3f}) "
                        f"ori=({ori['x']:.3f}, {ori['y']:.3f}, {ori['z']:.3f}, {ori['w']:.3f})"
                    )
                else:
                    print(f"[WARN] Unexpected message schema from {client_addr}: {data}")
                    continue

                # 저장
                if jointpos_to_save is not None:
                    filepath = self.write_jointpos_json(jointpos_to_save)
                    if filepath:
                        print(f"[SAVE] jointpos 저장: {os.path.basename(filepath)}")
        except websockets.exceptions.ConnectionClosed:
            print(f"클라이언트 연결 종료: {client_addr}")
        except Exception as e:
            print(f"[ERROR] Connection error with {client_addr}: {e}")

    async def run(self):
        """서버 시작"""
        print(f"WebSocket 서버 시작: ws://0.0.0.0:{self.port}")
        print("클라이언트 연결 대기 중...")

        async def handler(websocket, path=None):
            await self.handle_client(websocket, path or "")

        async with websockets.serve(handler, "0.0.0.0", self.port):
            await asyncio.Future()  # 무한 대기


def main():
    parser = argparse.ArgumentParser(description="WebSocket 서버: JointPos (joints + gripper pos) 수신 및 저장")
    parser.add_argument(
        "--port",
        type=int,
        default=8766,
        help="WebSocket 서버 포트 (기본값: 8766)"
    )
    parser.add_argument(
        "--save-dir",
        type=str,
        default=os.path.join(RUNTIME_DIR, "received_jointpos"),
        help="JointPos 저장 디렉토리"
    )
    parser.add_argument(
        "--no-save",
        action="store_true",
        help="JointPos 저장하지 않음 (테스트용)"
    )

    args = parser.parse_args()

    server = JointPosServer(
        port=args.port,
        save_dir=args.save_dir,
        save_jointpos=not args.no_save
    )

    try:
        asyncio.run(server.run())
    except KeyboardInterrupt:
        print("\n서버 종료 중...")


if __name__ == "__main__":
    main()


