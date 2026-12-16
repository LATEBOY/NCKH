"""Random arena spawner: generates 8 concentric ArUco pads + obstacles for Gazebo & ROS 2."""

from dataclasses import asdict, dataclass
import json
import math
from pathlib import Path
import random
from typing import List, Optional, Tuple


@dataclass
class PadPlacement:
    pad_id: int
    small_id: int
    enu_x: float
    enu_y: float
    ned_x: float
    ned_y: float


@dataclass
class ObstaclePlacement:
    name: str
    enu_x: float
    enu_y: float
    ned_x: float
    ned_y: float
    radius_m: float
    height_m: float


def ensure_pad_model_files(models_dir: Path, num_pads: int = 8) -> None:
    """Ensure Gazebo model.config and model.sdf exist for raruco_pad_1..num_pads."""
    for pad_id in range(1, num_pads + 1):
        pad_dir = models_dir / f"raruco_pad_{pad_id}"
        (pad_dir / "materials" / "textures").mkdir(parents=True, exist_ok=True)

        config_path = pad_dir / "model.config"
        if not config_path.exists():
            config_path.write_text(
                f"""<?xml version="1.0"?>
<model>
  <name>raruco_pad_{pad_id}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>Concentric nested RArUco landing pad ID {pad_id} (inner ID {10 + pad_id})</description>
</model>
""",
                encoding="utf-8",
            )

        sdf_path = pad_dir / "model.sdf"
        if not sdf_path.exists():
            sdf_path.write_text(
                f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="raruco_pad_{pad_id}">
    <static>true</static>
    <link name="pad_link">
      <collision name="pad_collision">
        <geometry>
          <box>
            <size>1.0 1.0 0.01</size>
          </box>
        </geometry>
      </collision>
      <visual name="pad_visual">
        <geometry>
          <box>
            <size>1.0 1.0 0.01</size>
          </box>
        </geometry>
        <material>
          <ambient>1 1 1 1</ambient>
          <diffuse>1 1 1 1</diffuse>
          <pbr>
            <metal>
              <albedo_map>materials/textures/raruco_pad_{pad_id}.png</albedo_map>
              <roughness>0.85</roughness>
              <metalness>0.0</metalness>
            </metal>
          </pbr>
        </material>
      </visual>
    </link>
  </model>
</sdf>
""",
                encoding="utf-8",
            )


def generate_random_layout(
    num_pads: int = 8,
    num_obstacles: int = 6,
    arena_size_m: float = 14.0,
    seed: Optional[int] = None,
    min_pad_spacing_m: float = 2.5,
    takeoff_clearance_m: float = 2.2,
    obstacle_pad_clearance_m: float = 1.65,
    obstacle_spacing_m: float = 1.9,
) -> Tuple[int, List[PadPlacement], List[ObstaclePlacement]]:
    """Sample collision-free random positions for pads and tall cylindrical obstacles."""
    used_seed = seed if seed is not None else random.SystemRandom().randint(1, 999_999)
    rng = random.Random(used_seed)

    margin = 1.6
    pads: List[PadPlacement] = []
    for pad_id in range(1, num_pads + 1):
        placed = False
        for _ in range(500):
            ex = round(rng.uniform(margin, arena_size_m - margin), 2)
            ey = round(rng.uniform(margin, arena_size_m - margin), 2)
            if math.hypot(ex, ey) < takeoff_clearance_m:
                continue
            if any(math.hypot(ex - p.enu_x, ey - p.enu_y) < min_pad_spacing_m for p in pads):
                continue
            # Gazebo ENU (x=East, y=North) -> PX4 Local NED (x=North=ey, y=East=ex)
            pads.append(
                PadPlacement(
                    pad_id=pad_id,
                    small_id=10 + pad_id,
                    enu_x=ex,
                    enu_y=ey,
                    ned_x=ey,
                    ned_y=ex,
                )
            )
            placed = True
            break
        if not placed:
            raise RuntimeError(f"Could not place pad {pad_id} in {arena_size_m}m arena.")

    obstacles: List[ObstaclePlacement] = []
    obs_margin = 1.8
    for obs_idx in range(1, num_obstacles + 1):
        for _ in range(500):
            radius = round(rng.uniform(0.45, 0.65), 2)
            height = round(rng.uniform(4.8, 5.6), 2)
            ex = round(rng.uniform(obs_margin, arena_size_m - obs_margin), 2)
            ey = round(rng.uniform(obs_margin, arena_size_m - obs_margin), 2)
            if math.hypot(ex, ey) < takeoff_clearance_m + radius + 0.4:
                continue
            if any(
                math.hypot(ex - p.enu_x, ey - p.enu_y) < (obstacle_pad_clearance_m + radius)
                for p in pads
            ):
                continue
            if any(
                math.hypot(ex - o.enu_x, ey - o.enu_y) < (obstacle_spacing_m + radius + o.radius_m)
                for o in obstacles
            ):
                continue
            obstacles.append(
                ObstaclePlacement(
                    name=f"obstacle_pillar_{obs_idx}",
                    enu_x=ex,
                    enu_y=ey,
                    ned_x=ey,
                    ned_y=ex,
                    radius_m=radius,
                    height_m=height,
                )
            )
            break

    return used_seed, pads, obstacles


def render_world_sdf(
    pads: List[PadPlacement],
    obstacles: List[ObstaclePlacement],
    arena_size_m: float = 14.0,
) -> str:
    """Render complete Gazebo Harmonic SDF world containing pads and obstacles."""
    pad_blocks = "\n".join(
        f"""    <include>
      <uri>model://raruco_pad_{p.pad_id}</uri>
      <name>raruco_pad_{p.pad_id}</name>
      <pose>{p.enu_x:.2f} {p.enu_y:.2f} 0.005 0 0 0</pose>
    </include>"""
        for p in pads
    )

    obs_blocks = "\n".join(
        f"""    <model name="{o.name}">
      <static>true</static>
      <pose>{o.enu_x:.2f} {o.enu_y:.2f} {o.height_m / 2.0:.2f} 0 0 0</pose>
      <link name="pillar_link">
        <collision name="pillar_collision">
          <geometry>
            <cylinder>
              <radius>{o.radius_m:.2f}</radius>
              <length>{o.height_m:.2f}</length>
            </cylinder>
          </geometry>
        </collision>
        <visual name="pillar_visual">
          <geometry>
            <cylinder>
              <radius>{o.radius_m:.2f}</radius>
              <length>{o.height_m:.2f}</length>
            </cylinder>
          </geometry>
          <material>
            <ambient>0.85 0.30 0.15 1</ambient>
            <diffuse>0.90 0.35 0.15 1</diffuse>
          </material>
        </visual>
      </link>
    </model>"""
        for o in obstacles
    )

    return f"""<?xml version="1.0" encoding="UTF-8"?>
<sdf version="1.9">
  <world name="landing_arena">
    <physics type="ode">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>250</real_time_update_rate>
    </physics>

    <plugin name="gz::sim::systems::Physics" filename="gz-sim-physics-system"/>
    <plugin name="gz::sim::systems::UserCommands" filename="gz-sim-user-commands-system"/>
    <plugin name="gz::sim::systems::SceneBroadcaster" filename="gz-sim-scene-broadcaster-system"/>
    <plugin name="gz::sim::systems::Contact" filename="gz-sim-contact-system"/>
    <plugin name="gz::sim::systems::Imu" filename="gz-sim-imu-system"/>
    <plugin name="gz::sim::systems::AirPressure" filename="gz-sim-air-pressure-system"/>
    <plugin name="gz::sim::systems::ApplyLinkWrench" filename="gz-sim-apply-link-wrench-system"/>
    <plugin name="gz::sim::systems::NavSat" filename="gz-sim-navsat-system"/>
    <plugin name="gz::sim::systems::Magnetometer" filename="gz-sim-magnetometer-system"/>
    <plugin name="gz::sim::systems::Sensors" filename="gz-sim-sensors-system">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin name="gz::sim::systems::WindEffects" filename="gz-sim-wind-effects-system">
      <horizontal>
        <magnitude>
          <time_for_rise>5</time_for_rise>
          <noise type="gaussian">
            <mean>0.0</mean>
            <stddev>0.0</stddev>
          </noise>
        </magnitude>
        <direction>
          <time_for_rise>10</time_for_rise>
          <noise type="gaussian">
            <mean>0.0</mean>
            <stddev>0.0</stddev>
          </noise>
        </direction>
      </horizontal>
      <vertical>
        <noise type="gaussian">
          <mean>0.0</mean>
          <stddev>0.0</stddev>
        </noise>
      </vertical>
      <force_approximation_scaling_factor>0.15</force_approximation_scaling_factor>
    </plugin>

    <wind>
      <linear_velocity>0 0 0</linear_velocity>
    </wind>

    <magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>

    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>21.028511</latitude_deg>
      <longitude_deg>105.804817</longitude_deg>
      <elevation>10.0</elevation>
    </spherical_coordinates>

    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 18 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.3 0.3 0.3 1</specular>
      <direction>-0.3 0.2 -0.9</direction>
    </light>

    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>100 100</size>
            </plane>
          </geometry>
        </collision>
        <visual name="visual">
          <geometry>
            <plane>
              <normal>0 0 1</normal>
              <size>100 100</size>
            </plane>
          </geometry>
          <material>
            <ambient>0.45 0.50 0.45 1</ambient>
            <diffuse>0.45 0.50 0.45 1</diffuse>
          </material>
        </visual>
      </link>
    </model>

    <!-- {len(pads)} Random Concentric RArUco Landing Pads ({arena_size_m:.0f}m x {arena_size_m:.0f}m arena) -->
{pad_blocks}

    <!-- {len(obstacles)} Random Cylindrical Obstacles -->
{obs_blocks}
  </world>
</sdf>
"""


def spawn_arena(
    repo_dir: Path,
    num_pads: int = 8,
    num_obstacles: int = 6,
    arena_size_m: float = 14.0,
    seed: Optional[int] = None,
) -> dict:
    """Create missing pad models, randomize layout, and write SDF + arena_layout.json."""
    models_dir = repo_dir / "gazebo" / "models"
    world_path = repo_dir / "gazebo" / "worlds" / "landing_arena.sdf"
    layout_path = repo_dir / "config" / "arena_layout.json"

    ensure_pad_model_files(models_dir, num_pads=num_pads)
    used_seed, pads, obstacles = generate_random_layout(
        num_pads=num_pads,
        num_obstacles=num_obstacles,
        arena_size_m=arena_size_m,
        seed=seed,
    )

    world_path.parent.mkdir(parents=True, exist_ok=True)
    world_path.write_text(render_world_sdf(pads, obstacles, arena_size_m), encoding="utf-8")

    layout = {
        "seed": used_seed,
        "arena_size_m": arena_size_m,
        "num_pads": len(pads),
        "num_obstacles": len(obstacles),
        "pads": [asdict(p) for p in pads],
        "obstacles": [asdict(o) for o in obstacles],
    }
    layout_path.parent.mkdir(parents=True, exist_ok=True)
    layout_path.write_text(json.dumps(layout, indent=2), encoding="utf-8")
    return layout
