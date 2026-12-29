#!/usr/bin/env python3

"""
python3 rename_episodes.py \
  --dir /PATH/TO/DATASET/ \
  --start_index 200 \
  --prefix episode

Example:
    python rename_episodes.py \
      --dir ./orig_dataset \
      --start_index 200 \
      --prefix episode
"""

import os
from pathlib import Path
import argparse


def rename_hdf5_sequential(
    dir_path: str,
    start_index: int = 210,
    prefix: str = "episode",
) -> None:
    root = Path(dir_path)
    if not root.is_dir():
        raise NotADirectoryError(f"디렉토리를 찾을 수 없습니다: {root}")

    # 디렉토리 내 *.hdf5 파일들 정렬
    files = sorted(
        p for p in root.iterdir()
        if p.is_file() and p.name.lower().endswith(".hdf5")
    )
    if not files:
        print(f"HDF5 파일이 없습니다: {root}")
        return

    print("찾은 HDF5 파일 수:", len(files))
    for p in files:
        print(" -", p.name)

    # 1차: 최종 이름 매핑 계산
    mapping = {}
    for i, p in enumerate(files):
        new_idx = start_index + i
        new_name = f"{prefix}_{new_idx:05d}.hdf5"
        mapping[p] = root / new_name

    print("\n리네임 계획:")
    for src, dst in mapping.items():
        print(f" {src.name} -> {dst.name}")

    # 2단계 리네임 충돌 방지: 원본 -> temp -> 최종
    temp_mapping = {}
    for src, final_dst in mapping.items():
        temp_dst = src.with_name(src.name + ".tmp_renaming")
        print(f"TEMP:  {src.name} -> {temp_dst.name}")
        os.rename(src, temp_dst)
        temp_mapping[temp_dst] = final_dst

    for temp_src, final_dst in temp_mapping.items():
        print(f"FINAL: {temp_src.name} -> {final_dst.name}")
        os.rename(temp_src, final_dst)

    print("\n완료되었습니다.")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--dir",
        type=str,
        required=True,
        help="리네임할 HDF5 파일들이 들어있는 디렉토리",
    )
    parser.add_argument(
        "--start_index",
        type=int,
        default=210,
        help="시작 에피소드 인덱스 (기본: 210 → episode_00210.hdf5부터)",
    )
    parser.add_argument(
        "--prefix",
        type=str,
        default="episode",
        help="파일 이름 prefix (기본: episode)",
    )
    args = parser.parse_args()

    rename_hdf5_sequential(
        dir_path=args.dir,
        start_index=args.start_index,
        prefix=args.prefix,
    )


if __name__ == "__main__":
    main()