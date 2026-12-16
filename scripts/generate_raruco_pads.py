#!/usr/bin/env python3
"""Generate multi-scale RArUco-style landing pad textures (IDs 1-N) for Gazebo."""

import argparse
from pathlib import Path
import sys

try:
    import cv2
    import numpy as np
except ImportError as exc:
    print(
        "[ERROR] OpenCV (cv2) and numpy are required. "
        "Install with: sudo apt-get install python3-opencv python3-numpy",
        file=sys.stderr,
    )
    raise SystemExit(1) from exc


# Physical pad size in Gazebo: 1.0m x 1.0m -> 1024 x 1024 px (1 px ≈ 0.9766 mm)
# DICT_6X6_50 has an 8x8 cell grid (6x6 data + 1-cell black border) and min Hamming distance 13
# (corrects up to 7 bit errors). Using exact integer cell multiples:
# - Large marker: 768 px (0.75 m, 96 px/cell) with clean 128 px (1.33-cell) white quiet zone
# - Center hole:  192 px (exact 2x2 center cells of large marker)
# - Small marker: 128 px (0.125 m, 16 px/cell) with 32 px (2-cell) white quiet zone inside hole
PAD_PX = 1024
LARGE_MARKER_PX = 768   # 0.75 m (high-altitude acquisition from 4.0+ m; 96 px/cell)
CENTER_HOLE_PX = 192    # Exactly 2x2 center cells of the 8x8 large marker
SMALL_MARKER_PX = 128   # 0.125 m (close-range precision landing down to 0.20 m; 16 px/cell)
ARUCO_DICT_NAME = "DICT_6X6_50"


def _draw_marker(aruco_dict, marker_id: int, size_px: int) -> np.ndarray:
    """Render an ArUco marker across OpenCV 4.6 (drawMarker) and 4.7+ (generateImageMarker)."""
    if hasattr(cv2.aruco, "generateImageMarker"):
        return cv2.aruco.generateImageMarker(aruco_dict, marker_id, size_px)
    return cv2.aruco.drawMarker(aruco_dict, marker_id, size_px)


def build_pad_texture(pad_id: int, aruco_dict) -> np.ndarray:
    """Create a 1024x1024 concentric nested RArUco pad with clean white quiet zones."""
    canvas = np.full((PAD_PX, PAD_PX, 3), 255, dtype=np.uint8)

    # Large marker (ID = pad_id) centered on the pad (keep outer 128 px pure white quiet zone)
    large_marker = _draw_marker(aruco_dict, pad_id, LARGE_MARKER_PX)
    large_bgr = cv2.cvtColor(large_marker, cv2.COLOR_GRAY2BGR)
    lx0 = (PAD_PX - LARGE_MARKER_PX) // 2
    ly0 = (PAD_PX - LARGE_MARKER_PX) // 2
    canvas[ly0 : ly0 + LARGE_MARKER_PX, lx0 : lx0 + LARGE_MARKER_PX] = large_bgr

    # White quiet-zone hole covering the center 2x2 cells of the large marker
    hx0 = (PAD_PX - CENTER_HOLE_PX) // 2
    hy0 = (PAD_PX - CENTER_HOLE_PX) // 2
    canvas[hy0 : hy0 + CENTER_HOLE_PX, hx0 : hx0 + CENTER_HOLE_PX] = 255

    # Small precision marker (ID = 10 + pad_id) concentrically centered inside the hole
    small_id = 10 + pad_id
    small_marker = _draw_marker(aruco_dict, small_id, SMALL_MARKER_PX)
    small_bgr = cv2.cvtColor(small_marker, cv2.COLOR_GRAY2BGR)
    sx0 = (PAD_PX - SMALL_MARKER_PX) // 2
    sy0 = (PAD_PX - SMALL_MARKER_PX) // 2
    canvas[sy0 : sy0 + SMALL_MARKER_PX, sx0 : sx0 + SMALL_MARKER_PX] = small_bgr

    return canvas


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate concentric RArUco pad textures.")
    parser.add_argument("--num-pads", type=int, default=8, help="Number of pads to generate (default: 8)")
    args = parser.parse_args()

    repo_dir = Path(__file__).resolve().parent.parent
    models_dir = repo_dir / "gazebo" / "models"
    dict_id = getattr(cv2.aruco, ARUCO_DICT_NAME)
    aruco_dict = cv2.aruco.getPredefinedDictionary(dict_id)

    for pad_id in range(1, args.num_pads + 1):
        tex_dir = models_dir / f"raruco_pad_{pad_id}" / "materials" / "textures"
        tex_dir.mkdir(parents=True, exist_ok=True)
        out_path = tex_dir / f"raruco_pad_{pad_id}.png"
        img = build_pad_texture(pad_id, aruco_dict)
        cv2.imwrite(str(out_path), img)
        print(
            f"Generated concentric {out_path} ({ARUCO_DICT_NAME}, "
            f"large ID={pad_id} [{LARGE_MARKER_PX}px], small ID={10 + pad_id} [{SMALL_MARKER_PX}px])"
        )


if __name__ == "__main__":
    main()
