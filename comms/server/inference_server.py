"""
OpenVLA-OFT 추론 + Action Chunk 전송 서버

camera_server.py / proprio_server.py 가 저장한 최신 이미지와 관절 상태를 읽어 추론하고,
결과(7 step x 5 dim, 절대 관절 위치)를 WebSocket(포트 8767)으로 로컬 PC에 전송한다.

openvla-oft 저장소의 모듈을 사용하므로 PYTHONPATH 에 추가해서 실행한다.
    export VLA_CHECKPOINT=/path/to/finetuned_checkpoint
    PYTHONPATH=/path/to/openvla-oft python inference_server.py
"""
from experiments.robot.libero.run_libero_eval import GenerateConfig
from experiments.robot.openvla_utils import get_action_head, get_processor, get_proprio_projector, get_vla, get_vla_action
from prismatic.vla.constants import NUM_ACTIONS_CHUNK, PROPRIO_DIM
import os
import time
import glob
import cv2
import sys
import json
import threading
import select
import termios
import tty
import asyncio
import websockets
from collections import deque
import numpy as np

# 실행 중 주고받는 파일(이미지/관절 상태/액션 청크)의 기준 폴더
RUNTIME_DIR = os.path.expanduser(os.environ.get("VLA_RUNTIME_DIR", "~/vla_runtime"))
FULL_DIR = os.path.join(RUNTIME_DIR, "received_front_images")
WRIST_DIR = os.path.join(RUNTIME_DIR, "received_side_images")
POLL_INTERVAL = 0.2  # seconds
PROPRIO_DIR = os.path.join(RUNTIME_DIR, "received_jointpos")  # proprio_server.py 저장 폴더

# WebSocket 서버 설정: action을 클라이언트에게 전송
WEBSOCKET_ENABLED = True  # WebSocket 전송 활성화 여부
WEBSOCKET_SERVER_PORT = 8767  # action 서버 포트
# Instantiate config (see class GenerateConfig in experiments/robot/libero/run_libero_eval.py for definitions)
cfg = GenerateConfig(
    pretrained_checkpoint = os.environ["VLA_CHECKPOINT"],
    use_l1_regression = True,
    use_diffusion = False,
    use_film = False,
    num_images_in_input = 2,
    use_proprio = True,
    load_in_8bit = False,
    load_in_4bit = False,
    center_crop = True,
    num_open_loop_steps = NUM_ACTIONS_CHUNK,
    unnorm_key = "omx_dataset",
)
# Load OpenVLA-OFT policy and inputs processor
vla = get_vla(cfg)
processor = get_processor(cfg)
# Load MLP action head to generate continuous actions (via L1 regression)
action_head = get_action_head(cfg, llm_dim=vla.llm_dim)
# Load proprio projector to map proprio to language embedding space
proprio_projector = get_proprio_projector(cfg, llm_dim=vla.llm_dim, proprio_dim=PROPRIO_DIM)


# 디렉토리에서 최신 JPG 경로+수정시간(mtime)과 이미지를 RGB np.uint8로 반환(없으면 None 3개)
def _read_latest_jpg(image_dir):
    pattern1 = os.path.join(image_dir, "*.jpg") # jpg 파일 패턴
    pattern2 = os.path.join(image_dir, "*.jpeg") # jpeg 파일 패턴
    files = glob.glob(pattern1) + glob.glob(pattern2) # 두 패턴 통합
    if not files: # 파일이 없으면 None 3개 반환
        return None, None, None
    latest_path = max(files, key=os.path.getmtime) # 수정시간 최신 파일
    bgr = cv2.imread(latest_path, cv2.IMREAD_COLOR) # BGR 이미지 읽기
    if bgr is None:
        return None, None, None
    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB) # BGR을 RGB로 변환
    return rgb.astype("uint8"), latest_path, os.path.getmtime(latest_path) # RGB 이미지, 경로, 수정시간 반환

# proprio_server.py가 저장하는 리스트 JSON을 로드한다.
# 우선적으로 고정 파일명 'jointpos_state.json'을 시도하고, 없으면 최신 *.json을 찾는다.
def _read_latest_proprio_json(dir_path):
    fixed_path = os.path.join(dir_path, "jointpos_state.json")
    candidate_paths = []
    if os.path.isfile(fixed_path):
        candidate_paths.append(fixed_path)
    else:
        pattern = os.path.join(dir_path, "*.json")
        files = glob.glob(pattern)
        if files:
            candidate_paths.append(max(files, key=os.path.getmtime))
    if not candidate_paths:
        return None, None, None
    path = candidate_paths[0]
    try:
        with open(path, "r") as f:
            data = json.load(f)
        # 리스트 형식만 허용: [q1, q2, q3, q4, gripper]
        if not (isinstance(data, list) and all(isinstance(v, (int, float)) for v in data)):
            return None, None, None
        # 길이 보정: 초과시 자르고, 부족시 0.0으로 패딩
        vec = list(data)[:PROPRIO_DIM] + [0.0] * max(0, PROPRIO_DIM - len(data))
        return vec, path, os.path.getmtime(path)
    except Exception:
        return None, None, None

# 입력 폴더 존재 검증 (wrist/proprio는 필요 시 검증)
if not os.path.isdir(FULL_DIR):
    print(f"Full image folder not found: {FULL_DIR}")
    sys.exit(0)
if cfg.num_images_in_input > 1 and not os.path.isdir(WRIST_DIR):
    print(f"Wrist image folder not found (required by num_images_in_input={cfg.num_images_in_input}): {WRIST_DIR}")
    sys.exit(0)
if cfg.use_proprio and not os.path.isdir(PROPRIO_DIR):
    print(f"Proprio folder not found (required by use_proprio=True): {PROPRIO_DIR}")
    sys.exit(0)

# ESC 키 감지를 위한 전역 플래그
esc_pressed = threading.Event()


class ActionServer:
    """
    WebSocket 서버: action을 받아서 연결된 클라이언트에게 전송
    """
    def __init__(self, port):
        self.port = port
        self.clients = set()  # 연결된 클라이언트들
        self.action_queue = deque(maxlen=1)  # 최신 action만 유지
    
    async def register_client(self, websocket):
        """클라이언트 등록"""
        self.clients.add(websocket)
        try:
            client_addr = websocket.remote_address
        except:
            client_addr = "unknown"
        print(f"Action 클라이언트 연결: {client_addr} (총 {len(self.clients)}개 연결)")
        
        # 연결 시 최신 action이 있으면 즉시 전송
        if self.action_queue:
            latest_action = self.action_queue[0]
            try:
                await websocket.send(latest_action)
            except:
                pass
    
    async def unregister_client(self, websocket):
        """클라이언트 등록 해제"""
        self.clients.discard(websocket)
        try:
            client_addr = websocket.remote_address
        except:
            client_addr = "unknown"
        print(f"Action 클라이언트 연결 종료: {client_addr} (총 {len(self.clients)}개 연결)")
    
    async def broadcast_action(self, action_data):
        """모든 연결된 클라이언트에게 action 전송"""
        if not self.clients:
            return
        
        # action을 JSON 문자열로 변환
        if isinstance(action_data, str):
            message = action_data
        else:
            message = json.dumps(action_data)
        
        # 최신 action 저장
        self.action_queue.clear()
        self.action_queue.append(message)
        
        # 모든 클라이언트에게 전송
        disconnected = set()
        for client in self.clients:
            try:
                await client.send(message)
            except websockets.exceptions.ConnectionClosed:
                disconnected.add(client)
            except Exception as e:
                print(f"Action 전송 오류: {e}")
                disconnected.add(client)
        
        # 연결이 끊어진 클라이언트 제거
        for client in disconnected:
            await self.unregister_client(client)
    
    async def handle_client(self, websocket, path):
        """클라이언트 연결 처리"""
        await self.register_client(websocket)
        try:
            # 클라이언트가 메시지를 보내면 에코 (선택사항)
            async for message in websocket:
                pass  # 클라이언트로부터 메시지를 받을 필요 없음
        except websockets.exceptions.ConnectionClosed:
            pass
        finally:
            await self.unregister_client(websocket)
    
    async def run(self):
        """서버 시작"""
        print(f"Action 전송 서버 시작: ws://0.0.0.0:{self.port}")
        print("클라이언트 연결 대기 중...")
        
        # websockets 15.x 호환성: 핸들러는 (websocket) 또는 (websocket, path) 형태를 지원
        # path는 선택적이므로 기본값을 None으로 설정
        async def handler(websocket, path=None):
            await self.handle_client(websocket, path or "")
        
        # 서버 시작
        async with websockets.serve(handler, "0.0.0.0", self.port):
            await asyncio.Future()  # 무한 대기


def check_esc_key():
    """백그라운드에서 ESC 키 입력을 감지하는 함수 (Linux 호환)"""
    global esc_pressed
    # 터미널 설정 저장
    old_settings = termios.tcgetattr(sys.stdin)
    try:
        # 터미널을 raw 모드로 설정 (키 입력을 즉시 받기 위해)
        tty.setraw(sys.stdin.fileno())
        while True:
            # select를 사용하여 입력이 있는지 확인 (non-blocking)
            if select.select([sys.stdin], [], [], 0.1)[0]:
                key = sys.stdin.read(1)
                # ESC 키는 '\x1b' (27)
                if key == '\x1b':
                    esc_pressed.set()
                    break
            time.sleep(0.01)  # CPU 사용량 줄이기
    finally:
        # 터미널 설정 복원
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)

print(f"Realtime mode: reading newest JPG from '{FULL_DIR}' and '{WRIST_DIR}' (if present).")
print("Press ESC to return to prompt input. Ctrl-C to stop.")

# WebSocket action 서버 초기화 및 별도 스레드에서 실행
action_server = None
action_server_thread = None
action_server_loop = None

if WEBSOCKET_ENABLED:
    # action 서버 인스턴스 생성
    action_server = ActionServer(WEBSOCKET_SERVER_PORT)
    print(f"[*] Action 서버 시작: 포트 {WEBSOCKET_SERVER_PORT}")
    
    # action_server_loop을 외부에서 정의
    action_server_loop = asyncio.new_event_loop()
    
    # 별도 스레드에서 action 서버 실행
    def run_action_server():
        """별도 스레드에서 action 서버 실행"""
        asyncio.set_event_loop(action_server_loop)
        action_server_loop.run_until_complete(action_server.run())
    
    action_server_thread = threading.Thread(target=run_action_server, daemon=True)
    action_server_thread.start()
    # 서버가 시작될 때까지 잠시 대기
    time.sleep(0.5)
    print(f"[*] Action 서버 실행 중...")

try:
    while True:     # 바깥 루프: 프롬프트 입력 → 내부 추론 루프
        # ESC 키 감지 플래그 리셋
        esc_pressed.clear()
        
        # 프롬프트 입력: 작업 설명을 사용자가 지정
        try:
            user_task = input("Enter task description (e.g., 'pick up the red block'):\n> ").strip()
        except EOFError:
            user_task = ""
        if not user_task:
            user_task = "pick up the red block"
        
        print(f"\n[*] Task saved: '{user_task}'")
        print("[*] Monitoring images... (Press ESC to return to prompt)")
        
        # ESC 키 감지 스레드 시작
        esc_thread = threading.Thread(target=check_esc_key, daemon=True)
        esc_thread.start()

        last_full_path, last_full_mtime = None, None # 마지막 풀 이미지 경로, 수정시간
        last_wrist_path, last_wrist_mtime = None, None # 마지막 손목 이미지 경로, 수정시간
        last_proprio_path, last_proprio_mtime = None, None # 마지막 proprio 파일 경로/수정시간

        while True: # 내부 루프: 새 이미지 오는 동안 추론 반복
            # ESC 키 체크
            if esc_pressed.is_set():
                print("\n[*] ESC pressed. Returning to prompt.")
                break  # 내부 루프 종료 → 프롬프트로 복귀
            
            full_img, full_path, full_mtime = _read_latest_jpg(FULL_DIR)
            wrist_img, wrist_path, wrist_mtime = (None, None, None)
            if cfg.num_images_in_input > 1 and os.path.isdir(WRIST_DIR):
                wrist_img, wrist_path, wrist_mtime = _read_latest_jpg(WRIST_DIR)
            proprio_vec, proprio_path, proprio_mtime = (None, None, None)
            if cfg.use_proprio and os.path.isdir(PROPRIO_DIR):
                proprio_vec, proprio_path, proprio_mtime = _read_latest_proprio_json(PROPRIO_DIR)
            
            if full_img is None or (cfg.num_images_in_input > 1 and wrist_img is None):
                time.sleep(POLL_INTERVAL)
                continue
            
            # 변경 감지: 이미지가 업데이트되었는지 확인
            unchanged_full = (last_full_path == full_path and last_full_mtime == full_mtime)
            unchanged_wrist = True
            if cfg.num_images_in_input > 1:
                unchanged_wrist = (last_wrist_path == wrist_path and last_wrist_mtime == wrist_mtime)
            
            # 이미지가 변경되었을 때만 추론 수행
            if unchanged_full and unchanged_wrist:
                time.sleep(POLL_INTERVAL)
                continue
            
            # 상태 업데이트
            last_full_path, last_full_mtime = full_path, full_mtime
            if cfg.num_images_in_input > 1:
                last_wrist_path, last_wrist_mtime = wrist_path, wrist_mtime
            if cfg.use_proprio:
                last_proprio_path, last_proprio_mtime = proprio_path, proprio_mtime
            
            # Observation 구성 및 추론
            observation = {
                "full_image": full_img,
                "task_description": user_task,  # 버퍼에 저장된 자연어 명령 사용
            }
            if wrist_img is not None:
                observation["wrist_image"] = wrist_img
            if cfg.use_proprio:
                if proprio_vec is not None:
                    observation["state"] = proprio_vec
                else:
                    observation["state"] = [0.0] * PROPRIO_DIM
            
            # VLA 액션 생성 (시퀀셜하게 실행)
            actions = get_vla_action(cfg, vla, processor, observation, observation["task_description"], action_head, proprio_projector)
            print("Generated action chunk:")
            for i, act in enumerate(actions):
                print(f"[{i:02d}]", act)
            
            # WebSocket을 통해 action 전송 (활성화된 경우)
            if action_server and action_server_loop and WEBSOCKET_ENABLED:
                try:
                    # 전체 action chunk 를 전송 (어떤 step 을 쓸지는 로컬 제어 노드가 결정)
                    # numpy array를 리스트로 변환
                    action_list = []
                    for act in actions:
                        if isinstance(act, np.ndarray):
                            action_list.append(act.tolist())
                        else:
                            action_list.append(act)
                    
                    action_data = {
                        "type": "action",
                        "timestamp": time.time(),
                        "action": action_list,  # 전체 액션 청크 전송
                        "instruction": user_task
                    }
                    # 별도 스레드의 이벤트 루프에서 실행
                    future = asyncio.run_coroutine_threadsafe(
                        action_server.broadcast_action(action_data),
                        action_server_loop
                    )
                    # 전송 완료 대기 (타임아웃 1초)
                    future.result(timeout=1.0)
                except Exception as e:
                    print(f"[경고] WebSocket 전송 실패: {e}")
            
            time.sleep(POLL_INTERVAL)
except KeyboardInterrupt:
    print("\nStopped.")
