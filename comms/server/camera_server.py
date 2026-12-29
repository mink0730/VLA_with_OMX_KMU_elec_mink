#!/usr/bin/env python3
"""
원격 서버: WebSocket으로 이미지를 받아서 저장

사용법:
    python camera_server.py --view front   # Top-view 카메라 (포트 8765)
    python camera_server.py --view side    # 손목 카메라 (포트 9876)
"""
import argparse
import asyncio
import websockets
import json
import base64
import cv2
import numpy as np
import os
from datetime import datetime
import time

# 실행 중 주고받는 파일(이미지/관절 상태/액션 청크)의 기준 폴더
RUNTIME_DIR = os.path.expanduser(os.environ.get("VLA_RUNTIME_DIR", "~/vla_runtime"))

VIEW_PORTS = {"front": 8765, "side": 9876}


class CameraServer:
    def __init__(self, port, view="front", save_dir=None, save_images=True):
        self.port = port
        self.save_dir = save_dir
        self.save_images = save_images
        self.frame_count = 0
        self.last_fps_time = time.time()
        self.image_filename = f"{view}_latest_image.jpg"  # 항상 같은 파일명으로 덮어쓰기
        
        # 저장 디렉토리 생성
        if self.save_dir and self.save_images:
            os.makedirs(self.save_dir, exist_ok=True)
            print(f"이미지 저장 경로: {self.save_dir}")
            print(f"저장 파일명: {self.image_filename} (항상 덮어쓰기)")
    
    def decode_image(self, image_base64):
        """base64로 인코딩된 이미지를 디코딩"""
        try:
            # base64 디코딩
            image_bytes = base64.b64decode(image_base64)
            
            # numpy array로 변환
            nparr = np.frombuffer(image_bytes, np.uint8)
            
            # OpenCV 이미지로 디코딩
            frame = cv2.imdecode(nparr, cv2.IMREAD_COLOR)
            
            return frame
        except Exception as e:
            print(f"이미지 디코딩 오류: {e}")
            return None
    
    def save_image(self, frame, timestamp):
        """이미지를 파일로 저장 (항상 같은 파일명으로 덮어쓰기)"""
        if not self.save_images or not self.save_dir:
            return
        
        # 항상 같은 파일명으로 저장 (덮어쓰기)
        filepath = os.path.join(self.save_dir, self.image_filename)
        
        # 이미지 저장 (기존 파일이 있으면 덮어쓰기)
        cv2.imwrite(filepath, frame)
        
        return filepath
    
    async def handle_client(self, websocket, path):
        """클라이언트 연결 처리"""
        try:
            client_addr = websocket.remote_address
        except:
            client_addr = "unknown"
        print(f"클라이언트 연결: {client_addr}")
        
        try:
            async for message in websocket:
                # JSON 메시지 파싱
                try:
                    data = json.loads(message)
                except json.JSONDecodeError:
                    print("잘못된 JSON 메시지")
                    continue
                
                # 메시지 타입 확인
                if data.get("type") != "image":
                    continue
                
                # 이미지 데이터 추출
                image_base64 = data.get("data")
                timestamp = data.get("timestamp", time.time())
                width = data.get("width")
                height = data.get("height")
                
                if not image_base64:
                    continue
                
                # 이미지 디코딩
                frame = self.decode_image(image_base64)
                if frame is None:
                    continue
                
                # 이미지 저장
                if self.save_images:
                    filepath = self.save_image(frame, timestamp)
                    if filepath:
                        # FPS가 높으면 매 프레임마다 출력하지 않고 주기적으로만 출력
                        if self.frame_count % 30 == 0:  # 30프레임마다 한 번씩만 출력
                            print(f"이미지 저장: {os.path.basename(filepath)} (크기: {width}x{height})")
                
                # 통계 출력
                self.frame_count += 1
                current_time = time.time()
                if current_time - self.last_fps_time >= 1.0:
                    fps = self.frame_count / (current_time - self.last_fps_time)
                    print(f"수신 중... FPS: {fps:.1f}, 총 프레임: {self.frame_count}")
                    self.frame_count = 0
                    self.last_fps_time = current_time
                
                # 서버에서 이미지를 처리할 수 있도록 반환 (선택사항)
                # 예: OpenVLA 모델에 입력
                # await self.process_image(frame)
                
        except websockets.exceptions.ConnectionClosed:
            print(f"클라이언트 연결 종료: {client_addr}")
        except Exception as e:
            print(f"오류 발생: {e}")
    
    async def process_image(self, frame):
        """이미지 처리 (예: OpenVLA 모델에 입력)"""
        # 여기에 OpenVLA 모델 추론 코드를 추가할 수 있습니다
        # 예:
        # action = openvla_model.predict(frame, instruction="pick up the red block")
        pass
    
    async def run(self):
        """서버 시작"""
        print(f"WebSocket 서버 시작: ws://0.0.0.0:{self.port}")
        print("클라이언트 연결 대기 중...")
        
        # websockets 15.x 호환성: 핸들러는 (websocket) 또는 (websocket, path) 형태를 지원
        # path는 선택적이므로 기본값을 None으로 설정
        async def handler(websocket, path=None):
            await self.handle_client(websocket, path or "")
        
        # 서버 시작
        async with websockets.serve(handler, "0.0.0.0", self.port):
            await asyncio.Future()  # 무한 대기


def main():
    parser = argparse.ArgumentParser(description="WebSocket 서버: 카메라 이미지 수신 및 저장")
    parser.add_argument("--view", choices=sorted(VIEW_PORTS), default="front", help="카메라 종류")
    parser.add_argument(
        "--port",
        type=int,
        default=None,
        help="WebSocket 서버 포트 (기본값: front 8765, side 9876)"
    )
    parser.add_argument(
        "--save-dir",
        type=str,
        default=None,
        help="이미지 저장 디렉토리 (기본값: $VLA_RUNTIME_DIR/received_<view>_images)"
    )
    parser.add_argument(
        "--no-save",
        action="store_true",
        help="이미지 저장하지 않음 (테스트용)"
    )
    
    args = parser.parse_args()
    
    server = CameraServer(
        port=args.port or VIEW_PORTS[args.view],
        view=args.view,
        save_dir=args.save_dir or os.path.join(RUNTIME_DIR, f"received_{args.view}_images"),
        save_images=not args.no_save
    )
    
    try:
        asyncio.run(server.run())
    except KeyboardInterrupt:
        print("\n서버 종료 중...")


if __name__ == "__main__":
    main()

