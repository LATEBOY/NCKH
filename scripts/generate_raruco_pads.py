#!/usr/bin/env python3
"""Generate multi-scale RArUco-style landing pad textures (IDs 1-4) for Gazebo."""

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
PAD_PX = 1024
LARGE_MARKER_PX = 560   # ~0.547 m (high-altitude acquisition from 4.0 m)
SMALL_MARKER_PX = 160   # ~0.156 m (close-range precision landing < 0.8 m)


def _draw_marker(aruco_dict, marker_id: int, size_px: int) -> np.ndarray:
    """Render an ArUco marker across OpenCV 4.6 (drawMarker) and 4.7+ (generateImageMarker)."""
    if hasattr(cv2.aruco, "generateImageMarker"):
        return cv2.aruco.generateImageMarker(aruco_dict, marker_id, size_px)
    return cv2.aruco.drawMarker(aruco_dict, marker_id, size_px)


def build_pad_texture(pad_id: int, aruco_dict) -> np.ndarray:
    """Create a 1024x1024 white pad with a large primary marker and small precision marker."""
    canvas = np.full((PAD_PX, PAD_PX, 3), 255, dtype=np.uint8)

    # Outer border for visual clarity in Gazebo
    cv2.rectangle(canvas, (8, 8), (PAD_PX - 9, PAD_PX - 9), (40, 40, 40), thickness=6)

    # Large marker (ID = pad_id) placed on the left half
    large_marker = _draw_marker(aruco_dict, pad_id, LARGE_MARKER_PX)
    large_bgr = cv2.cvtColor(large_marker, cv2.COLOR_GRAY2BGR)
    lx0 = 70
    ly0 = (PAD_PX - LARGE_MARKER_PX) // 2
    canvas[ly0 : ly0 + LARGE_MARKER_PX, lx0 : lx0 + LARGE_MARKER_PX] = large_bgr

    # Small precision marker (ID = 10 + pad_id) placed on the right half
    small_id = 10 + pad_id
    small_marker = _draw_marker(aruco_dict, small_id, SMALL_MARKER_PX)
    small_bgr = cv2.cvtColor(small_marker, cv2.COLOR_GRAY2BGR)
    sx0 = 750
    sy0 = (PAD_PX - SMALL_MARKER_PX) // 2
    canvas[sy0 : sy0 + SMALL_MARKER_PX, sx0 : sx0 + SMALL_MARKER_PX] = small_bgr

    # Subtle crosshair at pad center (0, 0)
    cx, cy = PAD_PX // 2, PAD_PX // 2
    cv2.line(canvas, (cx - 20, cy), (cx + 20, cy), (0, 120, 255), 3)
    cv2.line(canvas, (cx, cy - 20), (cx, cy + 20), (0, 120, 255), 3)

    return canvas


def main() -> None:
    repo_dir = Path(__file__).resolve().parent.parent
    models_dir = repo_dir / "gazebo" / "models"
    aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)

    for pad_id in range(1, 5):
        tex_dir = models_dir / f"raruco_pad_{pad_id}" / "materials" / "textures"
        tex_dir.mkdir(parents=True, exist_ok=True)
        out_path = tex_dir / f"raruco_pad_{pad_id}.png"
        img = build_pad_texture(pad_id, aruco_dict)
        cv2.imwrite(str(out_path), img)
        print(f"Generated {out_path} (large ID={pad_id}, small ID={10 + pad_id})")


if __name__ == "__main__":
    main()
