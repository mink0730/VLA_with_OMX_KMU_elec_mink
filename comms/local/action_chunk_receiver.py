#!/usr/bin/env python3
"""
로컬 컴퓨터: WebSocket 클라이언트로 서버에서 jointpos_chunk (7x5)를 받아서 출력 및 저장

사용법:
    python action_chunk_receiver.py --server ws://<SERVER_IP>:8767
"""
import argparse
import asyncio
import websockets
import json
import time
import os
from datetime import datetime
from pathlib import Path

# 추론 서버 주소: 환경변수 VLA_SERVER_HOST 또는 --server 로 지정
SERVER_HOST = os.environ.get("VLA_SERVER_HOST", "localhost")
# 실행 중 주고받는 파일(이미지/관절 상태/액션 청크)의 기준 폴더
RUNTIME_DIR = os.path.expanduser(os.environ.get("VLA_RUNTIME_DIR", "~/vla_runtime"))


class JointPosChunkReceiver:
    """
    WebSocket 클라이언트: 서버로부터 jointpos_chunk (7x5)를 수신
    """
    def __init__(self, server_url, save_dir=None, save_chunks=True):
        self.server_url = server_url
        self.save_dir = save_dir
        self.save_chunks = save_chunks
        self.chunk_count = 0
        self.last_chunk_time = time.time()
        self.chunk_filename = "latest_action_chunk.json"  # 기존 경로와 호환 위해 파일명 유지
        
        # 저장 디렉토리 생성
        if self.save_dir and self.save_chunks:
            Path(self.save_dir).mkdir(parents=True, exist_ok=True)
            print(f"JointPos chunk 저장 경로: {self.save_dir}")
            print(f"저장 파일명: {self.chunk_filename} (항상 덮어쓰기)")
    
    def save_jointpos_chunk(self, chunk_data, raw_json_string=None):
        """jointpos_chunk를 파일로 저장 (항상 같은 파일명으로 덮어쓰기)
        
        Args:
            chunk_data: 파싱된 딕셔너리 (출력용)
            raw_json_string: 원본 JSON 문자열 (저장용, 있으면 이것을 사용)
        """
        if not self.save_chunks or not self.save_dir:
            return None
        
        # 항상 같은 파일명으로 저장 (덮어쓰기)
        filepath = Path(self.save_dir) / self.chunk_filename
        
        # 원본 JSON 문자열이 있으면 그대로 저장 (파싱/재인코딩 불필요)
        if raw_json_string:
            with open(filepath, 'w') as f:
                f.write(raw_json_string)
        else:
            # 파싱된 데이터를 JSON으로 저장 (indent로 보기 좋게)
            with open(filepath, 'w') as f:
                json.dump(chunk_data, f, indent=2)
        
        return filepath
    
    async def run(self):
        """서버에 연결하고 jointpos_chunk (7x5) 수신"""
        print(f"서버에 연결 중: {self.server_url}")
        
        while True:
            try:
                async with websockets.connect(self.server_url) as websocket:
                    print(f"서버 연결 성공!")
                    
                    async for message in websocket:
                        # 원본 JSON 문자열 저장 (파싱 전에 보관)
                        raw_json = message
                        
                        # JSON 메시지 파싱 (출력 및 검증용)
                        try:
                            data = json.loads(message)
                        except json.JSONDecodeError:
                            print("잘못된 JSON 메시지")
                            continue
                        
                        # 메시지 타입 확인
                        chunk_type = data.get("type")
                        if chunk_type not in ("jointpos", "joint", "action"):
                            continue
                        
                        # jointpos_chunk 데이터 추출 (7x5 형태 기대)
                        jointpos_chunk = (
                            data.get("jointpos")
                            or data.get("joint")
                            or data.get("action")
                            or []
                        )
                        instruction = data.get("instruction", "")
                        timestamp = data.get("timestamp", time.time())
                        
                        if not jointpos_chunk:
                            continue
                        
                        # jointpos_chunk 출력
                        self.chunk_count += 1
                        current_time = time.time()
                        
                        # jointpos_chunk 상세 정보 출력 (7x5 형태)
                        print(f"\n[JointPos Chunk #{self.chunk_count}] {datetime.now().strftime('%H:%M:%S.%f')[:-3]}")
                        print(f"  명령: {instruction}")
                        print(f"  JointPos Chunk (7 steps x 5 dims):")
                        
                        # 7x5 형태로 출력
                        for step_idx, step_action in enumerate(jointpos_chunk):
                            if len(step_action) >= 5:
                                print(
                                    f"    Step {step_idx}: [joint1={step_action[0]:.6f}, joint2={step_action[1]:.6f}, "
                                    f"joint3={step_action[2]:.6f}, joint4={step_action[3]:.6f}, gripper={step_action[4]:.6f}]"
                                )
                            else:
                                print(f"    Step {step_idx}: {step_action}")
                        
                        # jointpos_chunk 저장 (동기 저장으로 순서 보장, 출력과 저장 파일 일치)
                        if self.save_chunks:
                            filepath = self.save_jointpos_chunk(data, raw_json_string=raw_json)
                        
                        # FPS 계산 및 출력 (1초마다)
                        if current_time - self.last_chunk_time >= 1.0:
                            fps = self.chunk_count / (current_time - self.last_chunk_time)
                            print(f"\n수신 중... FPS: {fps:.1f}, 총 JointPos Chunk: {self.chunk_count}")
                            self.chunk_count = 0
                            self.last_chunk_time = current_time
                            
            except websockets.exceptions.ConnectionClosed:
                print("서버 연결이 끊어졌습니다. 재연결 시도 중...")
                await asyncio.sleep(2)
            except Exception as e:
                print(f"오류 발생: {e}")
                import traceback
                traceback.print_exc()
                print("재연결 시도 중...")
                await asyncio.sleep(2)


def main():
    parser = argparse.ArgumentParser(description="WebSocket 클라이언트: JointPos Chunk (7x5) 수신 및 저장")
    parser.add_argument(
        "--server",
        type=str,
        default=f"ws://{SERVER_HOST}:8767",
        help="WebSocket 서버 주소 (기본값: ws://$VLA_SERVER_HOST:8767)"
    )
    parser.add_argument(
        "--save-dir",
        type=str,
        default=os.path.join(RUNTIME_DIR, "received_action_chunks"),
        help="JointPos chunk 저장 디렉토리 (기본값: $VLA_RUNTIME_DIR/received_action_chunks)"
    )
    parser.add_argument(
        "--no-save",
        action="store_true",
        help="JointPos chunk 저장하지 않음 (테스트용)"
    )
    
    args = parser.parse_args()
    
    receiver = JointPosChunkReceiver(
        server_url=args.server,
        save_dir=args.save_dir,
        save_chunks=not args.no_save
    )
    
    try:
        asyncio.run(receiver.run())
    except KeyboardInterrupt:
        print("\n클라이언트 종료 중...")


if __name__ == "__main__":
    main()
