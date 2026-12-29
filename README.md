# VLA with OpenMANIPULATOR-X

[OpenVLA-OFT](https://github.com/moojink/openvla-oft)로 ROBOTIS OpenMANIPULATOR-X를 제어하는 ROS 2 패키지와 통신 도구입니다.
GPU 서버에서 추론하고, 로봇 제어 PC가 WebSocket으로 결과를 받아 로봇을 움직입니다.

![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-blue) ![Python 3.10](https://img.shields.io/badge/Python-3.10-blue)

**데모**: [측면](https://youtube.com/shorts/RV490SnGkHs) · [후면](https://youtube.com/shorts/LY8K_YnTaNs)

## 주요 기능

- 카메라 2대의 영상, 로봇 상태, 추론 결과를 WebSocket으로 실시간 송수신
- 관절 위치를 직접 출력하는 모델을 사용해 역기구학 없이 제어
- 그리퍼 위치·토크 제한과 미세 떨림 방지
- 카메라와 관절 데이터를 에피소드 단위 HDF5로 기록
- 색상, 노이즈, 블러를 이용한 데이터 증강

## 시스템 구조

```mermaid
flowchart LR
    subgraph LOCAL[로봇 제어 PC]
        CAM[camera_client x2]
        PRO[proprio_client]
        RCV[action_chunk_receiver]
        PUB[joint_1st_step_pub_node]
        CTRL[joint_ctrl_node]
    end
    subgraph SERVER[GPU 서버]
        CS[camera_server x2]
        PS[proprio_server]
        INF[inference_server<br/>OpenVLA-OFT]
    end
    ROBOT[OpenMANIPULATOR-X<br/>OpenCR]

    CAM -- "이미지 :8765 / :9876" --> CS --> INF
    PRO -- "관절 상태 :8766" --> PS --> INF
    INF -- "action chunk :8767" --> RCV
    RCV -- JSON --> PUB
    PUB -- "/joint_position_cmd<br/>/gripper_cmd" --> CTRL
    CTRL --> ROBOT
    ROBOT -- /joint_states --> PRO
```

## 요구 사항

| | 로봇 제어 PC | GPU 서버 |
|---|---|---|
| OS | Ubuntu 22.04 | Linux |
| 소프트웨어 | ROS 2 Humble, Python 3.10 | openvla-oft 실행 환경 |
| 하드웨어 | OpenMANIPULATOR-X, OpenCR, RealSense 카메라 2대 | NVIDIA GPU |

파인튜닝한 체크포인트와 데이터셋은 포함되어 있지 않습니다.

## 설치

### 로봇 제어 PC

```bash
git clone https://github.com/mink0730/VLA_with_OMX_KMU_elec_mink.git
cd VLA_with_OMX_KMU_elec_mink

# ROBOTIS 패키지를 받고 설정 패치 적용
vcs import src < dependencies.repos
git -C src/open_manipulator apply "$PWD/patches/open_manipulator_x.patch"

rosdep install --from-paths src --ignore-src -r -y
pip install -r requirements.txt
colcon build --symlink-install
source install/setup.bash
```

### GPU 서버

1. [openvla-oft](https://github.com/moojink/openvla-oft)를 설치합니다.
2. openvla-oft 환경에 `websockets`와 `opencv-python`이 없으면 설치합니다.
3. `prismatic/vla/constants.py`를 이 로봇에 맞게 수정합니다.

   ```python
   "NUM_ACTIONS_CHUNK": 7, "ACTION_DIM": 5, "PROPRIO_DIM": 5
   ```

4. 이 저장소를 받습니다. 서버에서는 `comms/server`만 사용합니다.

`inference_server.py`의 `unnorm_key`는 `omx_dataset`입니다. 다른 이름의 데이터셋으로 학습했다면 바꿔 주세요.

## 사용법

각 명령은 별도의 터미널에서 실행합니다.

### 1. 서버 실행

```bash
cd comms/server
python camera_server.py --view front
python camera_server.py --view side
python proprio_server.py
VLA_CHECKPOINT=/path/to/checkpoint PYTHONPATH=/path/to/openvla-oft python inference_server.py
```

### 2. 로봇 연결

```bash
ros2 launch open_manipulator_x_bringup hardware.launch.py port_name:=/dev/ttyACM0
ros2 launch vla_bridge_pkg joint_ctrl.launch.py use_sim:=false
```

### 3. 서버와 통신 시작

터미널마다 `export VLA_SERVER_HOST=<서버 IP>`를 먼저 설정합니다.

```bash
python3 comms/local/camera_client.py --view front --realsense --rs-serial <시리얼> --fps 15
python3 comms/local/camera_client.py --view side  --realsense --rs-serial <시리얼> --fps 15
ros2 run vla_bridge_pkg proprio_client
python3 comms/local/action_chunk_receiver.py
```

### 4. 명령 입력과 제어

`inference_server.py` 터미널에 작업을 입력합니다. `ESC`를 누르면 다시 입력할 수 있습니다.

```
> pick up the purple box and put it in the delivery box
```

제어 노드를 실행하면 로봇이 움직입니다. 주변을 비우고 전원을 바로 끌 수 있는 상태에서 실행하세요.

```bash
ros2 run vla_bridge_pkg joint_1st_step_pub_node
```

## 데이터 수집

```bash
ros2 launch vla_bridge_pkg dual_camera.launch.py high_serial:=<시리얼> wrist_serial:=<시리얼>
ros2 run vla_bridge_pkg saving_dataset --ros-args \
  -p output_dir:=$HOME/datasets/raw \
  -p task_description:="pick up the purple box and put it in the delivery box"

# 에피소드 기록 시작 / 종료 및 저장
ros2 service call /saving_dataset/start_episode std_srvs/srv/Trigger
ros2 service call /saving_dataset/stop_episode std_srvs/srv/Trigger
```

### 증강

```bash
python3 dataset/color_augment.py --input_dir ~/datasets/raw --output_dir ~/datasets/color
python3 dataset/noise_blur_augment.py --input_dir ~/datasets/color --output_dir ~/datasets/color_noise
```

원본과 합칠 때 파일 이름이 겹치면 `dataset/rename_episodes.py --dir <폴더> --start_index <번호>`로 번호를 바꿉니다.

### HDF5 형식

| 경로 | 형태 | 내용 |
|---|---|---|
| `observations/images/cam_high` | `(T, H, W, 3)` uint8 | Top-view RGB |
| `observations/images/cam_wrist` | `(T, H, W, 3)` uint8 | 손목 RGB |
| `observations/qpos`, `qvel`, `effort` | `(T, 5)` float32 | 관절 4개 + 그리퍼 |
| `action` | `(T, 5)` float32 | 액션 토픽이 없으면 `qpos`와 동일 |
| `timestamp` | `(T,)` float64 | 기록 시각(초) |
| 속성 `language_instruction` | 문자열 | 작업 명령 |

## 설정

### 환경변수

| 이름 | 기본값 | 설명 |
|---|---|---|
| `VLA_SERVER_HOST` | `localhost` | 추론 서버 주소 |
| `VLA_RUNTIME_DIR` | `~/vla_runtime` | 이미지, 관절 상태, 추론 결과를 저장하는 폴더 |
| `VLA_CHECKPOINT` | 필수 | 파인튜닝한 체크포인트 경로 (서버) |

### ROS 2 노드

| 노드 | 역할 | 주요 파라미터 (기본값) |
|---|---|---|
| `joint_1st_step_pub_node` | action chunk를 관절·그리퍼 명령으로 발행 | `json_file_path`, `read_period` (1.0), `gripper_max_effort` (20.0) |
| `joint_ctrl_node` | 명령을 관절·그리퍼 컨트롤러로 전달 | - |
| `proprio_client` | 관절 상태를 서버로 전송 | 인자 `--server`, `--rate` (5) |
| `saving_dataset` | 에피소드 기록 | `output_dir`, `task_description`, `target_frequency` (5.0), `start_index` (0) |

### 통신 형식

| 포트 | 방향 | 내용 |
|---|---|---|
| 8765 | PC → 서버 | Top-view 이미지 (JPEG, base64 JSON) |
| 9876 | PC → 서버 | 손목 이미지 (JPEG, base64 JSON) |
| 8766 | PC → 서버 | `[joint1, joint2, joint3, joint4, gripper]` |
| 8767 | 서버 → PC | `{"type": "action", "timestamp": ..., "action": [[5개 값] x 7], "instruction": ...}` |

`action`의 관절 값은 절대 위치(rad)입니다. 제어 노드는 관절에 첫 번째 step을, 그리퍼에 네 번째 step을 사용합니다.

## 저장소 구성

```
comms/server/          이미지·관절 상태 수신, 추론 서버
comms/local/           이미지 전송, action chunk 수신
dataset/               데이터 증강, 에피소드 번호 변경
src/vla_bridge_pkg/    ROS 2 패키지 (legacy/: 역기구학 기반 이전 방식)
docs/legacy/           이전 방식 문서
patches/               open_manipulator 설정 패치
dependencies.repos     ROBOTIS 패키지 버전
```

## 주의 사항

- WebSocket 통신에 암호화와 인증이 없습니다. 신뢰할 수 있는 네트워크나 VPN 안에서만 사용하세요.
- 충돌 감지 기능이 없습니다. 추론한 관절 위치가 그대로 로봇에 전달됩니다.

## 라이선스

`vla_bridge_pkg`는 `package.xml`에 명시한 Apache-2.0을 따릅니다. OpenVLA-OFT와 ROBOTIS 패키지는 각 저장소의 라이선스를 따릅니다.
