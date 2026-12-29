#!/usr/bin/env python3
"""
ROS 2 Episode Recorder (기본 5 Hz)
==============================

이 노드는 다음 신호를 실시간으로 모아서 에피소드 단위의 HDF5 파일(OM-X raw 포맷)을 생성합니다.

1. 카메라 RGB 이미지 다중 채널
   - 필수: 상단 카메라(`cam_high`)
   - 선택: 손목 카메라(`cam_wrist`)
2. 조인트 상태 (`sensor_msgs/JointState`)
   - qpos / qvel / effort (gripper 포함, 파라미터로 지정)
3. 실행한 액션 벡터 (`std_msgs/Float64MultiArray`, optional)

작동 방식
---------
- 타이머(target_frequency)가 실행 중(recording=True)일 때마다 스냅샷을 버퍼에 저장합니다.
- `~/start_episode` 서비스를 호출하면 버퍼가 초기화되고 기록이 시작됩니다.
- `~/stop_episode` 서비스를 호출하면 현재까지 버퍼에 쌓인 데이터를
  `output_dir/episode_<idx>.hdf5` 형태로 저장하고 기록을 종료합니다.
- 액션 토픽을 수신하지 못하면 같은 시점의 관절 위치(qpos)를 action으로 저장합니다.

기본 파라미터
-------------
- `camera_topic`       : `/camera/cam_high/color/image_raw`
- `wrist_camera_topic` : `/camera/cam_wrist/color/image_raw`
- `joint_state_topic`  : `/joint_states`
- `action_topic`       : `/openvla/action_vector` (빈 문자열이면 사용 안함)
- `joint_names`        : `["joint1","joint2","joint3","joint4","gripper_left_joint"]`
- `target_frequency`   : `5.0` (Hz)
- `output_dir`         : `~/oft/datasets/raw_hdf5`

사용 예
-------
1. 노드 실행
   ```
   ros2 run vla_bridge_pkg saving_dataset --ros-args \
     -p output_dir:=~/oft/datasets/raw_hdf5 \
     -p camera_topic:=/my/cam/image \
     -p action_topic:=/teleop/action_vector
   ```
2. 별도 터미널에서 에피소드 제어
   ```
   # 기록 시작
   ros2 service call /saving_dataset/start_episode std_srvs/srv/Trigger
   # 기록 종료 & 저장
   ros2 service call /saving_dataset/stop_episode  std_srvs/srv/Trigger
   ```
"""

from __future__ import annotations

import os
from copy import deepcopy
from functools import partial
from dataclasses import dataclass, field
from typing import Dict, List, Optional

import h5py
import numpy as np
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Trigger


@dataclass
class EpisodeBuffer:
    """에피소드 하나에 해당하는 시퀀스 데이터를 담는 버퍼."""

    camera_names: List[str]
    images: Dict[str, List[np.ndarray]] = field(init=False)
    qpos: List[np.ndarray] = field(default_factory=list)
    qvel: List[np.ndarray] = field(default_factory=list)
    effort: List[np.ndarray] = field(default_factory=list)
    actions: List[Optional[np.ndarray]] = field(default_factory=list)
    timestamps: List[float] = field(default_factory=list)

    def __post_init__(self) -> None:
        self.images = {name: [] for name in self.camera_names}

    #버퍼를 초기화하는 메서드
    def clear(self) -> None:
        for img_list in self.images.values():
            img_list.clear()
        self.qpos.clear()
        self.qvel.clear()
        self.effort.clear()
        self.actions.clear()
        self.timestamps.clear()

    #버퍼에 데이터를 추가하는 메서드
    def append(
        self,
        images: Dict[str, np.ndarray],
        qpos: np.ndarray,
        qvel: np.ndarray,
        effort: np.ndarray,
        action: Optional[np.ndarray],
        stamp: float,
    ) -> None:
        for cam_name in self.camera_names:
            if cam_name not in images:
                raise KeyError(f"Missing camera frame for {cam_name}")
            self.images[cam_name].append(images[cam_name].copy())
        self.qpos.append(qpos.astype(np.float32).copy())
        self.qvel.append(qvel.astype(np.float32).copy())
        self.effort.append(effort.astype(np.float32).copy())
        self.actions.append(None if action is None else action.astype(np.float32).copy())
        self.timestamps.append(float(stamp))

    def __len__(self) -> int:  # pragma: no cover - 단순 helper
        first_camera = self.camera_names[0]
        return len(self.images[first_camera])

    @property #데코레이터: 메서드를 변수처럼 사용할 수 있게 함(클래스 내에서 호출 시 괄호 생략 가능)
    def has_explicit_action(self) -> bool:
        return all(action is not None for action in self.actions) and len(self.actions) > 0
    #버퍼 안에 있는 모든 timestep에 대해 “action이 실제로 기록되어 있는지” 확인.
    
    #버퍼에 쌓인 raw 리스트들을 학습/저장에 바로 쓸 수 있는 깔끔한 Numpy 배열 4개로 바꾸는 메서드(to_numpy)
    def to_numpy(self) -> tuple[Dict[str, np.ndarray], np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        if len(self) == 0:
            raise RuntimeError("버퍼가 비어있어 numpy 배열로 변환할 수 없습니다.")

        img_arrays = {
            cam_name: np.stack(img_list).astype(np.uint8) for cam_name, img_list in self.images.items()
        }
        qpos_array = np.stack(self.qpos).astype(np.float32)
        qvel_array = np.stack(self.qvel).astype(np.float32)
        effort_array = np.stack(self.effort).astype(np.float32)
        ts_array = np.array(self.timestamps, dtype=np.float64)

        if self.has_explicit_action:
            action_array = np.stack([a for a in self.actions if a is not None]).astype(np.float32)
        else:
            action_array = qpos_array.copy()

        return img_arrays, qpos_array, qvel_array, effort_array, action_array, ts_array


class EpisodeRecorderNode(Node):
    """카메라 + 조인트 + 액션을 모아 HDF5로 저장하는 ROS2 노드."""

    def __init__(self) -> None:
        super().__init__("saving_dataset")

        # ==== 파라미터 선언 ====
        self.declare_parameter("camera_topic", "/camera/cam_high/color/image_raw")
        self.declare_parameter("joint_state_topic", "/joint_states")
        self.declare_parameter("wrist_camera_topic", "/camera/cam_wrist/color/image_raw")
        self.declare_parameter("action_topic", "/openvla/action_vector")
        self.declare_parameter("joint_names", ["joint1", "joint2", "joint3", "joint4", "gripper_left_joint"])
        self.declare_parameter("target_frequency", 5.0)
        self.declare_parameter("output_dir", os.path.expanduser("~/oft/datasets/raw_hdf5"))
        self.declare_parameter("episode_prefix", "episode")
        self.declare_parameter("start_index", 0)
        self.declare_parameter("task_description", "describe the task here")

        # ==== 파라미터 읽기 ====
        self.camera_topic = self.get_parameter("camera_topic").get_parameter_value().string_value
        self.joint_state_topic = self.get_parameter("joint_state_topic").get_parameter_value().string_value
        self.wrist_camera_topic = self.get_parameter("wrist_camera_topic").get_parameter_value().string_value
        self.action_topic = self.get_parameter("action_topic").get_parameter_value().string_value
        joint_names_param = self.get_parameter("joint_names").get_parameter_value().string_array_value
        self.joint_names = list(joint_names_param) if joint_names_param else []
        self.target_frequency = self.get_parameter("target_frequency").get_parameter_value().double_value
        self.output_dir = self.get_parameter("output_dir").get_parameter_value().string_value or os.path.expanduser(
            "~/oft/datasets/raw_hdf5"
        )
        self.episode_prefix = self.get_parameter("episode_prefix").get_parameter_value().string_value or "episode"
        self.episode_index = int(self.get_parameter("start_index").get_parameter_value().integer_value)
        self.task_description = (
            self.get_parameter("task_description").get_parameter_value().string_value or "describe the task here"
        )

        os.makedirs(self.output_dir, exist_ok=True)
        self.get_logger().info(f"[Config] output_dir={self.output_dir}")

        # ==== 상태 변수 ====
        self.camera_topics = {"cam_high": self.camera_topic}
        if self.wrist_camera_topic:
            self.camera_topics["cam_wrist"] = self.wrist_camera_topic   #손목 카메라 토픽 추가
        self.camera_names = list(self.camera_topics.keys())  #카메라 이름 리스트 생성

        self.bridge = CvBridge()
        self.buffer = EpisodeBuffer(camera_names=self.camera_names)
        self.recording = False
        self.latest_images: Dict[str, Optional[np.ndarray]] = {name: None for name in self.camera_names}
        self.image_stamp: Optional[Time] = None
        self.latest_qpos: Optional[np.ndarray] = None
        self.latest_qvel: Optional[np.ndarray] = None
        self.latest_effort: Optional[np.ndarray] = None
        self.latest_action: Optional[np.ndarray] = None
        self.joint_index_map = None  # type: Optional[dict[str, int]]
        self._warned_missing_images = False
        self._warned_missing_joint_data = False
        self._warned_missing_joint_names = False

        # QoS 설정 (이미지/조인트는 Best Effort, 액션은 Reliable 기본값)
        sensor_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
        )

        for cam_name, topic in self.camera_topics.items():
            self.create_subscription(
                Image,
                topic,
                partial(self.image_callback, camera_name=cam_name),
                sensor_qos,
            )
        self.joint_sub = self.create_subscription(JointState, self.joint_state_topic, self.joint_state_callback, sensor_qos)

        self.action_sub = None
        if self.action_topic:
            self.action_sub = self.create_subscription(
                Float64MultiArray, self.action_topic, self.action_callback, QoSProfile(depth=10)
            )
            self.get_logger().info(f"Action topic 사용: {self.action_topic}")
        else:
            self.get_logger().info("Action topic이 비어있어 qpos를 action으로 사용합니다.")

        # 샘플링 타이머
        timer_period = 1.0 / max(self.target_frequency, 1.0)
        self.timer = self.create_timer(timer_period, self.timer_callback)

        # 서비스 (start/stop)
        self.start_srv = self.create_service(Trigger, "~/start_episode", self.start_episode_callback)
        self.stop_srv = self.create_service(Trigger, "~/stop_episode", self.stop_episode_callback)

        self.get_logger().info(
            f"EpisodeRecorderNode 준비 완료. camera_topic={self.camera_topic}, joint_topic={self.joint_state_topic}, "
            f"freq={self.target_frequency:.2f} Hz"
        )

    # ==== 콜백 ====
    def image_callback(self, msg: Image, camera_name: str) -> None:
        try:
            image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="rgb8")
            self.latest_images[camera_name] = deepcopy(image)
            self.image_stamp = Time.from_msg(msg.header.stamp)
        except CvBridgeError as exc:
            self.get_logger().error(f"CvBridge 변환 실패({camera_name}): {exc}")

    def joint_state_callback(self, msg: JointState) -> None:
        if not self.joint_names:
            self.joint_names = list(msg.name)
        if self.joint_index_map is None:
            self.joint_index_map = {name: idx for idx, name in enumerate(msg.name)}

        positions = []
        velocities = []
        efforts = []
        missing = []
        for joint in self.joint_names:
            idx = self.joint_index_map.get(joint)
            if idx is None or idx >= len(msg.position):
                missing.append(joint)
                continue
            positions.append(msg.position[idx])
            vel_value = msg.velocity[idx] if idx < len(msg.velocity) and len(msg.velocity) > 0 else 0.0
            eff_value = msg.effort[idx] if idx < len(msg.effort) and len(msg.effort) > 0 else 0.0
            velocities.append(vel_value)
            efforts.append(eff_value)

        if missing:
            if not self._warned_missing_joint_names:
                self.get_logger().warn(f"JointState에 다음 조인트가 없습니다: {missing}")
                self._warned_missing_joint_names = True
            return
        else:
            self._warned_missing_joint_names = False

        self.latest_qpos = np.array(positions, dtype=np.float32)
        self.latest_qvel = np.array(velocities, dtype=np.float32)
        self.latest_effort = np.array(efforts, dtype=np.float32)

    def action_callback(self, msg: Float64MultiArray) -> None:
        self.latest_action = np.array(msg.data, dtype=np.float32)

    def timer_callback(self) -> None:
        if not self.recording:
            return
        if any(self.latest_images[name] is None for name in self.camera_names):
            if not self._warned_missing_images:
                self.get_logger().warn("모든 카메라 프레임을 아직 수신하지 못했습니다.")
                self._warned_missing_images = True
            return
        else:
            self._warned_missing_images = False
        if (
            self.latest_qpos is None
            or self.latest_qvel is None
            or self.latest_effort is None
        ):
            if not self._warned_missing_joint_data:
                self.get_logger().warn("조인트 데이터를 아직 수신하지 못했습니다.")
                self._warned_missing_joint_data = True
            return
        else:
            self._warned_missing_joint_data = False

        timestamp = self.get_clock().now().nanoseconds / 1e9
        current_images = {name: self.latest_images[name] for name in self.camera_names}
        self.buffer.append(
            current_images,
            self.latest_qpos,
            self.latest_qvel,
            self.latest_effort,
            self.latest_action,
            timestamp,
        )

    # ==== 서비스 핸들러 ====
    def start_episode_callback(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        if self.recording:
            response.success = False
            response.message = "이미 기록 중입니다. 먼저 stop_episode를 호출하세요."
            return response

        self.buffer.clear()
        self.recording = True
        response.success = True
        response.message = "에피소드 기록을 시작합니다."
        self.get_logger().info(response.message)
        return response

    def stop_episode_callback(self, _request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        if not self.recording:
            response.success = False
            response.message = "현재 기록 중이 아닙니다."
            return response

        self.recording = False
        try:
            file_path = self._save_current_episode()
            response.success = True
            response.message = f"에피소드 저장 완료: {file_path}"
        except Exception as exc:  # pylint: disable=broad-except
            response.success = False
            response.message = f"저장 실패: {exc}"
            self.get_logger().error(response.message)

        return response

    # ==== 내부 로직 ====
    def _save_current_episode(self) -> str:
        if len(self.buffer) == 0:
            raise RuntimeError("버퍼에 저장된 샘플이 없습니다.")

        images_dict, qpos, qvel, effort, actions, timestamps = self.buffer.to_numpy()
        episode_len = qpos.shape[0]
        num_joints = qpos.shape[1]

        filename = f"{self.episode_prefix}_{self.episode_index:05d}.hdf5"
        file_path = os.path.join(self.output_dir, filename)

        with h5py.File(file_path, "w") as root:
            # 메타데이터
            root.attrs["fps"] = float(self.target_frequency)
            root.attrs["sample_count"] = int(episode_len)
            root.attrs["sim"] = False  # 실제 로봇 데이터라고 가정 (필요 시 파라미터로 노출 가능)
            root.attrs["language_instruction"] = self.task_description

            # 관측값 그룹
            obs_grp = root.create_group("observations")
            obs_grp.create_dataset("qpos", data=qpos, shape=(episode_len, num_joints))
            obs_grp.create_dataset("qvel", data=qvel, shape=(episode_len, num_joints))
            obs_grp.create_dataset("effort", data=effort, shape=(episode_len, num_joints))

            # 이미지 그룹 (카메라 이름은 OM-X 전처리에서 자동으로 감지)
            img_grp = obs_grp.create_group("images")
            for cam_name, img_array in images_dict.items():
                H, W, C = img_array.shape[1:]
                img_grp.create_dataset(
                    cam_name,
                    data=img_array,
                    compression="gzip",
                    compression_opts=4,
                    chunks=(1, H, W, C),
                )

            root.create_dataset("action", data=actions, shape=(episode_len, num_joints))
            root.create_dataset("timestamp", data=timestamps)

        self.get_logger().info(f"HDF5 저장 완료: {file_path} (samples={episode_len})")
        self.episode_index += 1
        self.buffer.clear()
        return file_path

    def destroy_node(self) -> None:
        if self.recording and len(self.buffer) > 0:
            try:
                self._save_current_episode()
            except Exception as exc:  # pylint: disable=broad-except
                self.get_logger().error(f"종료 중 에피소드 저장 실패: {exc}")
        super().destroy_node()


def main(args=None) -> None:  # pragma: no cover - ROS entry point
    rclpy.init(args=args)
    node = EpisodeRecorderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("EpisodeRecorderNode 종료 (KeyboardInterrupt)")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":  # pragma: no cover
    main()

