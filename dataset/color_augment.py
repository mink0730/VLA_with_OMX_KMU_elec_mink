"""
python3 color_augment.py --input_dir <원본 폴더> --output_dir <저장 폴더>
"""




import h5py
import numpy as np
import cv2
import os
import argparse


def adjust_brightness_contrast(img, alpha=1.0, beta=0.0):
    """
    img   : np.uint8 (H, W, C), BGR 또는 RGB 상관없이 채널 순서만 유지되면 됨
    alpha : contrast 계수 (1.0 근처)
    beta  : brightness shift (-30 ~ +30 정도)
    """
    out = img.astype(np.float32) * alpha + beta
    out = np.clip(out, 0, 255).astype(np.uint8)
    return out


def adjust_saturation(img, sat_scale=1.0):
    """
    img       : np.uint8 (H, W, C), RGB 기준으로 처리
    sat_scale : 채도 스케일 (0.8 ~ 1.2 정도)
    """
    # RGB → HSV
    hsv = cv2.cvtColor(img, cv2.COLOR_RGB2HSV).astype(np.float32)
    h, s, v = cv2.split(hsv)
    s = s * sat_scale
    s = np.clip(s, 0, 255)
    hsv = cv2.merge([h, s, v]).astype(np.uint8)
    # HSV → RGB
    out = cv2.cvtColor(hsv, cv2.COLOR_HSV2RGB)
    return out


def augment_image_color(
    img,
    contrast_range=(0.9, 1.1),
    brightness_range=(-15, 15),
    sat_range=(0.9, 1.1),
    p_color=0.8,
):
    """
    한 장의 이미지에 대해 밝기/대비/채도를 약하게 랜덤으로 바꿔주는 함수.

    img            : np.uint8 (H, W, C)
    contrast_range : 대비 (alpha) 범위
    brightness_range : 밝기 (beta) 범위
    sat_range      : 채도 스케일 범위
    p_color        : 색 변환을 적용할 확률
    """
    out = img.copy()

    if np.random.rand() > p_color:
        return out

    # 대비/밝기
    alpha = np.random.uniform(*contrast_range)      # 예: 0.9 ~ 1.1
    beta = np.random.uniform(*brightness_range)     # 예: -15 ~ +15
    out = adjust_brightness_contrast(out, alpha=alpha, beta=beta)

    # 채도
    sat_scale = np.random.uniform(*sat_range)       # 예: 0.9 ~ 1.1
    out = adjust_saturation(out, sat_scale=sat_scale)

    return out


def augment_episode_hdf5_color(
    input_path,
    output_path,
    contrast_range=(0.9, 1.1),
    brightness_range=(-15, 15),
    sat_range=(0.9, 1.1),
    p_color=0.8,
):
    """
    saving_dataset.py 가 만든 에피소드 HDF5를 입력으로 받아
    - 파일 구조는 그대로 유지
    - observations/images/* 에 있는 (T,H,W,C) 이미지들에만
      밝기/대비/채도 변화를 약하게 적용한 새 HDF5를 만든다.

    input_path  : 원본 episode_XXXXX.hdf5
    output_path : color augment version episode_XXXXX_color.hdf5
    """

    if not os.path.exists(input_path):
        raise FileNotFoundError(f"Input HDF5 not found: {input_path}")

    with h5py.File(input_path, "r") as f_in, \
         h5py.File(output_path, "w") as f_out:

        # 1) root attrs 복사
        for k, v in f_in.attrs.items():
            f_out.attrs[k] = v

        # 2) observations 그룹 처리
        if "observations" not in f_in:
            raise KeyError("'observations' group not found in input HDF5")

        obs_in = f_in["observations"]
        obs_out = f_out.create_group("observations")

        # qpos / qvel / effort 그대로 복사
        for name in ["qpos", "qvel", "effort"]:
            if name not in obs_in:
                raise KeyError(f"'observations/{name}' dataset not found in input HDF5")
            ds_in = obs_in[name]
            ds_out = obs_out.create_dataset(
                name,
                data=ds_in[()],
                shape=ds_in.shape,
                dtype=ds_in.dtype,
            )
            for k, v in ds_in.attrs.items():
                ds_out.attrs[k] = v

        # 3) images 그룹 처리 (여기가 밝기/채도/대비 증강 부분)
        if "images" not in obs_in:
            raise KeyError("'observations/images' group not found in input HDF5")

        img_in_group = obs_in["images"]
        img_out_group = obs_out.create_group("images")

        for cam_name, ds_in in img_in_group.items():
            data = ds_in[()]   # (T, H, W, C)
            if data.ndim != 4:
                raise ValueError(
                    f"images/{cam_name} must be 4D (T,H,W,C), got {data.shape}"
                )
            T, H, W, C = data.shape
            if data.dtype != np.uint8:
                raise TypeError(
                    f"images/{cam_name} dtype must be uint8, got {data.dtype}"
                )

            print(f"Color-augment camera '{cam_name}' with shape (T={T}, H={H}, W={W}, C={C})")

            data_aug = np.empty_like(data)
            for t in range(T):
                img = data[t]  # (H, W, C), uint8
                # OpenCV는 BGR 기준이지만, 여기서는 저장된 순서를 그대로 쓰면 됨
                img_aug = augment_image_color(
                    img,
                    contrast_range=contrast_range,
                    brightness_range=brightness_range,
                    sat_range=sat_range,
                    p_color=p_color,
                )
                data_aug[t] = img_aug

            # 원래와 비슷한 chunk/compression 설정
            chunks = ds_in.chunks if ds_in.chunks is not None else (1, H, W, C)
            ds_out = img_out_group.create_dataset(
                cam_name,
                data=data_aug,
                shape=data_aug.shape,
                dtype=data_aug.dtype,
                compression="gzip",
                compression_opts=4,
                chunks=chunks,
            )
            for k, v in ds_in.attrs.items():
                ds_out.attrs[k] = v

        # 4) root 레벨의 action / timestamp 그대로 복사
        for name in ["action", "timestamp"]:
            if name not in f_in:
                raise KeyError(f"'{name}' dataset not found in input HDF5")
            ds_in = f_in[name]
            ds_out = f_out.create_dataset(
                name,
                data=ds_in[()],
                shape=ds_in.shape,
                dtype=ds_in.dtype,
            )
            for k, v in ds_in.attrs.items():
                ds_out.attrs[k] = v

        print("Done.")
        print(f"Color-augmented episode HDF5 saved to: {output_path}")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--input", "-i", type=str, required=False,
        help="원본 에피소드 HDF5 경로 (예: episode_00010.hdf5). "
             "단일 파일만 증강할 때 사용"
    )
    parser.add_argument(
        "--output", "-o", type=str, required=False,
        help="밝기/채도/대비 증강 버전 HDF5 경로 (예: episode_00010_color.hdf5). "
             "단일 파일만 증강할 때 사용"
    )
    parser.add_argument(
        "--input_dir", type=str, default=None,
        help="원본 에피소드 HDF5들이 들어있는 디렉토리 경로. "
             "디렉토리 내 모든 *.hdf5 파일을 순차적으로 증강할 때 사용"
    )
    parser.add_argument(
        "--output_dir", type=str, default=None,
        help="증강된 HDF5들을 저장할 디렉토리 경로. "
             "존재하지 않으면 생성되며, 파일명은 원본과 동일하게 저장"
    )
    parser.add_argument(
        "--contrast_min", type=float, default=0.9,
        help="대비(alpha) 최소값 (기본=0.9)"
    )
    parser.add_argument(
        "--contrast_max", type=float, default=1.1,
        help="대비(alpha) 최대값 (기본=1.1)"
    )
    parser.add_argument(
        "--brightness_min", type=float, default=-15.0,
        help="밝기(beta) 최소값 (기본=-15)"
    )
    parser.add_argument(
        "--brightness_max", type=float, default=15.0,
        help="밝기(beta) 최대값 (기본=15)"
    )
    parser.add_argument(
        "--sat_min", type=float, default=0.9,
        help="채도 스케일 최소값 (기본=0.9)"
    )
    parser.add_argument(
        "--sat_max", type=float, default=1.1,
        help="채도 스케일 최대값 (기본=1.1)"
    )
    parser.add_argument(
        "--p_color", type=float, default=0.8,
        help="색 변환을 적용할 확률 (0~1, 기본=0.8)"
    )
    args = parser.parse_args()

    # 단일 파일 모드: input / output 사용
    if args.input is not None and args.output is not None:
        augment_episode_hdf5_color(
            input_path=args.input,
            output_path=args.output,
            contrast_range=(args.contrast_min, args.contrast_max),
            brightness_range=(args.brightness_min, args.brightness_max),
            sat_range=(args.sat_min, args.sat_max),
            p_color=args.p_color,
        )

    # 디렉토리 모드: input_dir / output_dir 사용
    elif args.input_dir is not None:
        if args.output_dir is None:
            raise ValueError("--input_dir 를 사용할 때는 --output_dir 도 반드시 지정해야 합니다.")

        os.makedirs(args.output_dir, exist_ok=True)

        hdf5_files = sorted(
            f for f in os.listdir(args.input_dir)
            if f.lower().endswith(".hdf5")
        )
        if not hdf5_files:
            raise FileNotFoundError(f"디렉토리에 HDF5 파일이 없습니다: {args.input_dir}")

        for fname in hdf5_files:
            in_path = os.path.join(args.input_dir, fname)
            # 기존 파일 이름을 그대로 사용해서 저장 (경로만 output_dir 로 변경)
            out_path = os.path.join(args.output_dir, fname)

            print(f"[Color Augment] {in_path} -> {out_path}")
            augment_episode_hdf5_color(
                input_path=in_path,
                output_path=out_path,
                contrast_range=(args.contrast_min, args.contrast_max),
                brightness_range=(args.brightness_min, args.brightness_max),
                sat_range=(args.sat_min, args.sat_max),
                p_color=args.p_color,
            )

    else:
        raise ValueError(
            "다음 두 가지 중 하나를 선택해서 사용해야 합니다:\n"
            "1) 단일 파일 모드: --input / --output\n"
            "2) 디렉토리 모드: --input_dir / --output_dir"
        )


if __name__ == "__main__":
    main()
