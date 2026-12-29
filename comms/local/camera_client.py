#!/usr/bin/env python3
"""
로컬 카메라/RealSense에서 프레임을 캡처하여 WebSocket으로 전송하는 클라이언트

서버는 `camera_server.py`를 사용해 실행하세요:
    python3 camera_server.py --view front

클라이언트 실행 예시(내 로컬에서):
    python3 camera_client.py --view front --realsense --rs-serial <SERIAL> --fps 15 --server ws://<SERVER_IP>:8765

옵션(일부):
    --realsense            RealSense 컬러 스트림 사용 (기본은 노트북 웹캠)
    --device 0             OpenCV 비디오 장치 인덱스
    --width 640 --height 480 --fps 15
    --jpeg-quality 80
"""
import argparse
import asyncio
import base64
import json
import os
import sys
import time
from typing import Optional, Tuple

import cv2
import numpy as np

try:
    import pyrealsense2 as rs  # 선택적
    HAS_RS = True
except Exception:
    HAS_RS = False

try:
    import websockets
except Exception as e:
    print("websockets 패키지가 필요합니다. 설치:\n  python3 -m pip install websockets")
    raise


# 추론 서버 주소: 환경변수 VLA_SERVER_HOST 또는 --server 로 지정
SERVER_HOST = os.environ.get("VLA_SERVER_HOST", "localhost")
VIEW_PORTS = {"front": 8765, "side": 9876}


def encode_jpeg_bgr(bgr: np.ndarray, quality: int) -> Tuple[bytes, Tuple[int, int]]:
    """BGR 이미지를 JPEG로 인코딩하고 (bytes, (w, h)) 반환"""
    height, width = bgr.shape[:2]
    params = [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)]
    ok, enc = cv2.imencode(".jpg", bgr, params)
    if not ok:
        raise RuntimeError("JPEG 인코딩 실패")
    return enc.tobytes(), (width, height)


class OpenCVCamera:
    def __init__(self, device_index: int, width: int, height: int, fps: int):
        self.cap = cv2.VideoCapture(device_index)
        # 해상도/프레임레이트 요청
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.cap.set(cv2.CAP_PROP_FPS, fps)
        if not self.cap.isOpened():
            raise RuntimeError(f"카메라를 열 수 없습니다: device={device_index}")

    def read(self) -> Optional[np.ndarray]:
        ok, frame = self.cap.read()
        return frame if ok else None

    def release(self):
        try:
            self.cap.release()
        except Exception:
            pass


class RealSenseCamera:
    def __init__(self, width: int, height: int, fps: int, serial: Optional[str] = None):
        if not HAS_RS:
            raise RuntimeError("pyrealsense2가 설치되어 있지 않습니다.")
        self.pipeline = rs.pipeline()
        self.config = rs.config()
        # 특정 RealSense 장치 시리얼을 지정한 경우 해당 장치로 바인딩
        if serial:
            self.config.enable_device(serial)
        self.config.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)
        try:
            self.pipeline_profile = self.pipeline.start(self.config)
        except Exception as e:
            raise RuntimeError(f"RealSense 파이프라인 시작 실패: {e}")

    def read(self) -> Optional[np.ndarray]:
        try:
            frames = self.pipeline.wait_for_frames(1000)
            color = frames.get_color_frame()
            if not color:
                return None
            img = np.asanyarray(color.get_data())
            return img
        except Exception:
            return None

    def release(self):
        try:
            self.pipeline.stop()
        except Exception:
            pass


async def send_frames(server_url: str,
                      camera_type: str,
                      width: int,
                      height: int,
                      fps: int,
                      jpeg_quality: int,
                      device_index: int,
                      preview: bool,
                      rs_serial: Optional[str] = None):
    """WebSocket 서버로 프레임 전송"""
    # 카메라 준비
    camera = None
    try:
        if camera_type == "realsense":
            camera = RealSenseCamera(width, height, fps, serial=rs_serial)
            print("[INFO] RealSense 컬러 스트림 사용")
        else:
            camera = OpenCVCamera(device_index, width, height, fps)
            print(f"[INFO] OpenCV 카메라 사용 (device={device_index})")
    except Exception as e:
        print(f"[ERR] 카메라 초기화 실패: {e}")
        return

    # 전송 주기
    period = 1.0 / max(1, fps)
    print(f"[INFO] WebSocket 연결 시도: {server_url}")
    try:
        async with websockets.connect(server_url, max_size=None) as ws:
            print("[INFO] WebSocket 연결 성공")
            last_stat = time.time()
            sent = 0
            while True:
                start = time.time()
                frame = camera.read()
                if frame is None:
                    # 프레임이 없으면 잠시 대기
                    await asyncio.sleep(0.01)
                    continue

                try:
                    jpg_bytes, (w, h) = encode_jpeg_bgr(frame, jpeg_quality)
                except Exception as e:
                    print(f"[WARN] JPEG 인코딩 실패: {e}")
                    await asyncio.sleep(0.01)
                    continue

                b64 = base64.b64encode(jpg_bytes).decode("ascii")
                payload = {
                    "type": "image",
                    "data": b64,
                    "timestamp": time.time(),
                    "width": w,
                    "height": h,
                }
                try:
                    await ws.send(json.dumps(payload))
                    sent += 1
                except Exception as e:
                    print(f"[ERR] WebSocket 전송 실패: {e}")
                    break

                # 통계 출력
                now = time.time()
                if now - last_stat >= 2.0:
                    print(f"[STAT] 전송 중... 최근 2초간 {sent/(now-last_stat):.1f} fps")
                    last_stat = now
                    sent = 0

                # 미리보기
                if preview:
                    try:
                        cv2.imshow("WS Client Preview", frame)
                        if (cv2.waitKey(1) & 0xFF) in (27, ord('q')):
                            break
                    except Exception:
                        pass

                # 주기 유지
                elapsed = time.time() - start
                wait = period - elapsed
                if wait > 0:
                    await asyncio.sleep(wait)
    except KeyboardInterrupt:
        print("\n[INFO] 사용자 중단")
    except Exception as e:
        print(f"[ERR] WebSocket 연결 오류: {e}")
    finally:
        try:
            camera.release()
        except Exception:
            pass
        try:
            cv2.destroyAllWindows()
        except Exception:
            pass
        print("[INFO] 클라이언트 종료")


def parse_args():
    parser = argparse.ArgumentParser(description="카메라 프레임을 WebSocket으로 전송하는 클라이언트")
    parser.add_argument("--view", choices=sorted(VIEW_PORTS), default="front", help="카메라 종류 (front: Top-view, side: 손목)")
    parser.add_argument("--server", type=str, default=None, help="WebSocket 서버 URL (기본값: ws://$VLA_SERVER_HOST:<view 포트>)")
    parser.add_argument("--realsense", action="store_true", help="RealSense 컬러 스트림 사용")
    parser.add_argument("--rs-serial", type=str, default=None, help="RealSense 장치 시리얼(두 대 이상 사용 시 지정)")
    parser.add_argument("--device", type=int, default=0, help="OpenCV 비디오 장치 인덱스")
    parser.add_argument("--width", type=int, default=640)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=int, default=10)
    parser.add_argument("--jpeg-quality", type=int, default=80)
    parser.add_argument("--preview", action="store_true", help="로컬 미리보기 창 표시")
    return parser.parse_args()


def main():
    args = parse_args()
    camera_type = "realsense" if args.realsense else "opencv"

    if camera_type == "realsense" and not HAS_RS:
        print("[ERR] pyrealsense2가 설치되어 있지 않습니다. 설치 후 --realsense 옵션을 사용하세요.")
        print("설치 예:  python3 -m pip install pyrealsense2  또는  apt의 python3-pyrealsense2")
        sys.exit(1)

    # 이벤트 루프 실행
    try:
        asyncio.run(
            send_frames(
                server_url=args.server or f"ws://{SERVER_HOST}:{VIEW_PORTS[args.view]}",
                camera_type=camera_type,
                width=args.width,
                height=args.height,
                fps=args.fps,
                jpeg_quality=args.jpeg_quality,
                device_index=args.device,
                preview=bool(args.preview),
                rs_serial=args.rs_serial,
            )
        )
    except KeyboardInterrupt:
        print("\n[INFO] 종료")


if __name__ == "__main__":
    main()


