import h5py
import numpy as np
import cv2
import os
import argparse
import glob
from pathlib import Path

# 사용 예:
#   python3 noise_blur_augment.py --input_dir <원본 폴더> --output_dir <저장 폴더>
#   python3 noise_blur_augment.py --input episode_00000.hdf5 --output episode_00000_noise.hdf5


def add_gaussian_noise_uint8(img, std=10):
    """
    img : np.uint8, shape (H, W, C)
    std : 0~255 기준 표준편차 (10~20 정도에서 시작 추천)
    """
    noise = np.random.randn(*img.shape) * std
    out = img.astype(np.float32) + noise
    out = np.clip(out, 0, 255).astype(np.uint8)
    return out


def add_gaussian_blur_uint8(img, ksize=3):
    """
    img   : np.uint8, shape (H, W, C)
    ksize : 3, 5 처럼 홀수 커널 크기
    """
    if ksize % 2 == 0:
        ksize += 1
    out = cv2.GaussianBlur(img, (ksize, ksize), 0)
    return out


def augment_image_uint8(img, noise_std=10, blur_ksize=3,
                        p_blur=0.7, p_noise=0.7):
    """
    한 장의 이미지에 대해:
      - 확률적으로 blur 적용
      - 확률적으로 noise 적용
    둘 다 적용될 수도 있고, 한 가지만 적용될 수도 있고, 아무것도 안 할 수도 있음.
    """
    out = img.copy()

    # blur
    if np.random.rand() < p_blur:
        out = add_gaussian_blur_uint8(out, ksize=blur_ksize)

    # noise
    if np.random.rand() < p_noise:
        out = add_gaussian_noise_uint8(out, std=noise_std)

    return out


def augment_episode_hdf5_same_structure(
    input_path,
    output_path,
    noise_std=10,
    blur_ksize=3,
    p_blur=0.7,
    p_noise=0.7,
):
    """
    saving_dataset.py 가 만든 에피소드 HDF5를 입력으로 받아
    - 파일 구조는 그대로 유지
    - observations/images/* 에 있는 이미지들만 노이즈+블러 적용
    한 새 HDF5를 만든다.
    """

    if not os.path.exists(input_path):
        raise FileNotFoundError(f"Input HDF5 not found: {input_path}")

    with h5py.File(input_path, "r") as f_in, \
         h5py.File(output_path, "w") as f_out:

        # 1) root attrs 복사
        for k, v in f_in.attrs.items():
            f_out.attrs[k] = v

        # 2) observations 그룹 생성 및 그 안 dataset 복사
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
            # 필요하면 attrs도 복사 가능
            for k, v in ds_in.attrs.items():
                ds_out.attrs[k] = v

        # 3) images 그룹 처리 (여기가 증강 핵심)
        if "images" not in obs_in:
            raise KeyError("'observations/images' group not found in input HDF5")

        img_in_group = obs_in["images"]
        img_out_group = obs_out.create_group("images")

        # cam_high, cam_wrist 등 모든 카메라에 대해 반복
        for cam_name, ds_in in img_in_group.items():
            # ds_in: (T, H, W, C), uint8, gzip, chunks=(1,H,W,C)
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

            print(f"Augmenting camera '{cam_name}' with shape (T={T}, H={H}, W={W}, C={C})")

            # 프레임별로 노이즈/블러 적용
            data_aug = np.empty_like(data)
            for t in range(T):
                img = data[t]  # (H, W, C)
                img_aug = augment_image_uint8(
                    img,
                    noise_std=noise_std,
                    blur_ksize=blur_ksize,
                    p_blur=p_blur,
                    p_noise=p_noise,
                )
                data_aug[t] = img_aug

            # 같은 compression / chunk 설정으로 새 dataset 생성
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

            # dataset attrs 있으면 복사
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
        print(f"Augmented episode HDF5 saved to: {output_path}")


def process_multiple_files(
    input_dir,
    output_dir,
    noise_std=10,
    blur_ksize=3,
    p_blur=0.7,
    p_noise=0.7,
    suffix="",
):
    """
    입력 디렉토리의 모든 HDF5 파일을 순차적으로 처리합니다.
    
    Args:
        input_dir: 입력 HDF5 파일들이 있는 디렉토리
        output_dir: 출력 HDF5 파일들을 저장할 디렉토리
        noise_std: 가우시안 노이즈 표준편차
        blur_ksize: 블러 커널 크기
        p_blur: blur 적용 확률
        p_noise: noise 적용 확률
        suffix: 출력 파일명에 추가할 접미사 (기본: 빈 문자열, 즉 원본 파일명과 동일)
    """
    input_dir = Path(input_dir)
    output_dir = Path(output_dir)
    
    if not input_dir.exists():
        raise FileNotFoundError(f"Input directory not found: {input_dir}")
    
    # 출력 디렉토리 생성
    output_dir.mkdir(parents=True, exist_ok=True)
    
    # 입력 디렉토리에서 모든 .hdf5 파일 찾기
    hdf5_files = sorted(input_dir.glob("*.hdf5"))
    
    if len(hdf5_files) == 0:
        print(f"No HDF5 files found in {input_dir}")
        return
    
    print(f"Found {len(hdf5_files)} HDF5 file(s) to process")
    print("-" * 60)
    
    # 각 파일을 순차적으로 처리
    for idx, input_file in enumerate(hdf5_files, 1):
        # 출력 파일명 생성 (기본: 원본 파일명과 동일, 필요시 suffix로만 변경)
        output_filename = input_file.stem + suffix + input_file.suffix
        output_path = output_dir / output_filename
        
        print(f"\n[{idx}/{len(hdf5_files)}] Processing: {input_file.name}")
        print(f"  Input:  {input_file}")
        print(f"  Output: {output_path}")
        
        try:
            augment_episode_hdf5_same_structure(
                input_path=str(input_file),
                output_path=str(output_path),
                noise_std=noise_std,
                blur_ksize=blur_ksize,
                p_blur=p_blur,
                p_noise=p_noise,
            )
            print(f"  ✓ Successfully processed {input_file.name}")
        except Exception as e:
            print(f"  ✗ Error processing {input_file.name}: {e}")
            continue
    
    print("\n" + "=" * 60)
    print(f"Processing complete! {len(hdf5_files)} file(s) processed.")


def main():
    parser = argparse.ArgumentParser(
        description="HDF5 에피소드 파일에 노이즈와 블러를 적용합니다."
    )
    
    # 단일 파일 처리 옵션 (하위 호환성)
    parser.add_argument(
        "--input", "-i", type=str, default=None,
        help="원본 에피소드 HDF5 파일 경로 (단일 파일 처리용)"
    )
    parser.add_argument(
        "--output", "-o", type=str, default=None,
        help="노이즈+블러 버전 HDF5 파일 경로 (단일 파일 처리용)"
    )
    
    # 여러 파일 처리 옵션
    parser.add_argument(
        "--input_dir", type=str, default=None,
        help="원본 HDF5 파일들이 있는 디렉토리 (여러 파일 처리용)"
    )
    parser.add_argument(
        "--output_dir", type=str, default=None,
        help="출력 HDF5 파일들을 저장할 디렉토리 (여러 파일 처리용)"
    )
    parser.add_argument(
        "--suffix", type=str, default="",
        help="출력 파일명에 추가할 접미사 (기본: '', 즉 원본 파일명과 동일)"
    )
    
    # 증강 파라미터
    parser.add_argument(
        "--noise_std", type=float, default=10.0,
        help="가우시안 노이즈 표준편차 (uint8 픽셀 기준, 기본=10)"
    )
    parser.add_argument(
        "--blur_ksize", type=int, default=3,
        help="블러 커널 크기 (3 또는 5 추천)"
    )
    parser.add_argument(
        "--p_blur", type=float, default=0.7,
        help="blur 적용 확률 (0~1)"
    )
    parser.add_argument(
        "--p_noise", type=float, default=0.7,
        help="noise 적용 확률 (0~1)"
    )
    
    args = parser.parse_args()

    if args.input is None and args.input_dir is None:
        parser.error("--input 또는 --input_dir 를 지정하세요.")
    if args.output_dir is None and (args.input is None or args.output is None):
        parser.error("--output_dir 를 지정하세요.")
    
    # 단일 파일 처리 모드 (--input이 지정된 경우)
    if args.input is not None:
        # --output을 지정하지 않으면,
        #   - 디렉토리는 --output_dir (또는 기본값)
        #   - 파일 이름은 입력 파일과 동일하게 사용
        if args.output is None:
            input_basename = os.path.basename(args.input)
            output_dir = args.output_dir
            os.makedirs(output_dir, exist_ok=True)
            output_path = os.path.join(output_dir, input_basename)
        else:
            output_path = args.output

        augment_episode_hdf5_same_structure(
            input_path=args.input,
            output_path=output_path,
            noise_std=args.noise_std,
            blur_ksize=args.blur_ksize,
            p_blur=args.p_blur,
            p_noise=args.p_noise,
        )
    
    # 여러 파일 처리 모드 (기본값 또는 --input_dir 지정 시)
    else:
        process_multiple_files(
            input_dir=args.input_dir,
            output_dir=args.output_dir,
            noise_std=args.noise_std,
            blur_ksize=args.blur_ksize,
            p_blur=args.p_blur,
            p_noise=args.p_noise,
            suffix=args.suffix,
        )


if __name__ == "__main__":
    main()
