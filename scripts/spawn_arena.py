#!/usr/bin/env python3
"""CLI wrapper to generate 8 ArUco pad textures/models and randomize arena + obstacles."""

import argparse
from pathlib import Path
import sys


REPO_DIR = Path(__file__).resolve().parent.parent
PKG_DIR = REPO_DIR / "ros2_ws" / "src" / "drone_precision_landing"
sys.path.insert(0, str(PKG_DIR))

from drone_precision_landing.arena_spawner import spawn_arena  # noqa: E402


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Randomly spawn ArUco landing pads and obstacles into landing_arena.sdf"
    )
    parser.add_argument("--num-pads", type=int, default=8, help="Number of ArUco pads (default: 8)")
    parser.add_argument(
        "--num-obstacles", type=int, default=6, help="Number of cylindrical obstacles (default: 6)"
    )
    parser.add_argument(
        "--arena-size", type=float, default=14.0, help="Square arena side length in meters (default: 14.0)"
    )
    parser.add_argument(
        "--seed", type=int, default=None, help="Optional RNG seed for reproducible layouts"
    )
    args = parser.parse_args()

    # Ensure pad textures exist for all pads
    tex_missing = any(
        not (REPO_DIR / "gazebo" / "models" / f"raruco_pad_{i}" / "materials" / "textures" / f"raruco_pad_{i}.png").is_file()
        for i in range(1, args.num_pads + 1)
    )
    if tex_missing:
        import subprocess

        subprocess.run(
            [sys.executable, str(REPO_DIR / "scripts" / "generate_raruco_pads.py"), "--num-pads", str(args.num_pads)],
            check=True,
        )

    layout = spawn_arena(
        repo_dir=REPO_DIR,
        num_pads=args.num_pads,
        num_obstacles=args.num_obstacles,
        arena_size_m=args.arena_size,
        seed=args.seed,
    )
    print(
        f"[spawn_arena] Seed={layout['seed']} | {layout['num_pads']} pads + "
        f"{layout['num_obstacles']} obstacles in {layout['arena_size_m']:.0f}m x {layout['arena_size_m']:.0f}m arena"
    )
    for p in layout["pads"]:
        print(f"  Pad {p['pad_id']} (small {p['small_id']}): ENU=({p['enu_x']:.2f}, {p['enu_y']:.2f}) | NED=({p['ned_x']:.2f}, {p['ned_y']:.2f})")
    for o in layout["obstacles"]:
        print(f"  {o['name']}: ENU=({o['enu_x']:.2f}, {o['enu_y']:.2f}) | NED=({o['ned_x']:.2f}, {o['ned_y']:.2f}) | r={o['radius_m']:.2f}m, h={o['height_m']:.2f}m")


if __name__ == "__main__":
    main()
