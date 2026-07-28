"""Render an optimized excitation trajectory as a video on MuJoCo."""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import imageio.v3 as iio
import mujoco
import numpy as np
import tyro

from ur5e_sim.core.layout import DofLayout
from ur5e_sim.core.model_builder import build_ur5e_model
from ur5e_sim.core.renderer import add_ee_frame_overlay
from ur5e_sim.identification.io import load_optimization_result, result_to_trajectory


@dataclass
class RenderPlaybackConfig:
    model: str = ""  # kept for backwards compat; unused (build_ur5e_model used instead)
    result_json: str = "results/excitation/latest/result.json"
    output: str = "results/excitation/latest/playback.mp4"
    width: int = 960
    height: int = 544
    camera: str | None = None
    fps_video: int = 30
    show_ee_frame: bool = True
    axis_length: float = 0.15
    playback_speed: float = 1.0
    multi_camera: bool = True
    save_frames: bool = False
    frames_dir: str = "results/frames"


GRID_CAMERAS = [
    ("overview", 130, -22, 1.90, (0.0, 0.60, 0.50)),
    ("top", 90, -90, 1.55, (0.0, 0.62, 0.50)),
    ("front", 270, -7, 1.50, (0.0, 0.62, 0.55)),
    ("side", 0, -7, 1.62, (0.0, 0.55, 0.55)),
]


def _render_single_view(
    renderer: mujoco.Renderer,
    model: mujoco.MjModel,
    data: mujoco.MjData,
    camera: mujoco.MjvCamera | str | None,
    show_ee_frame: bool,
    axis_length: float,
) -> np.ndarray:
    if camera is not None:
        renderer.update_scene(data, camera=camera)
    else:
        renderer.update_scene(data)
    if show_ee_frame:
        add_ee_frame_overlay(model, data, renderer.scene, axis_length)
    return renderer.render().copy()


def main() -> None:
    config = tyro.cli(RenderPlaybackConfig)

    print(f"Loading result from {config.result_json}")
    result = load_optimization_result(config.result_json)
    trajectory = result_to_trajectory(result)
    traj_fps = result.config.fps
    duration = result.config.duration
    n_steps = len(trajectory.time)
    print(f"Trajectory: {n_steps} steps, {duration:.1f}s, {traj_fps:.0f} fps")

    model, data = build_ur5e_model(payload_xml="scenes/objects/payload_flat.xml")

    tile_w = min(config.width, int(model.vis.global_.offwidth))
    tile_h = min(config.height, int(model.vis.global_.offheight))
    renderer = mujoco.Renderer(model, height=tile_h, width=tile_w)

    if config.multi_camera:
        cameras: list[mujoco.MjvCamera] = []
        for _, az, el, dist, la in GRID_CAMERAS:
            cam = mujoco.MjvCamera()
            cam.lookat[:] = la
            cam.distance, cam.azimuth, cam.elevation = dist, az, el
            cameras.append(cam)

    video_fps = config.fps_video
    speed = config.playback_speed
    video_duration = duration / speed
    n_video_frames = int(video_duration * video_fps)
    traj_indices = np.linspace(0, n_steps - 1, n_video_frames, dtype=int)

    print(
        f"Rendering {n_video_frames} frames at {video_fps} fps "
        f"({video_duration:.1f}s video, {speed}x speed)"
    )

    frames: list[np.ndarray] = []
    layout = DofLayout.from_model(model)
    n_joints = trajectory.position.shape[1]
    if n_joints != layout.n_arm:
        raise ValueError(f"Trajectory has {n_joints} joints, expected {layout.n_arm} (arm width)")
    frame_dirs: dict[str, Path] = {}

    if config.save_frames:
        base_dir = Path(config.frames_dir)
        if config.multi_camera:
            for name, *_ in GRID_CAMERAS:
                cam_dir = base_dir / name
                cam_dir.mkdir(parents=True, exist_ok=True)
                frame_dirs[name] = cam_dir
        else:
            label = config.camera or "default"
            cam_dir = base_dir / label
            cam_dir.mkdir(parents=True, exist_ok=True)
            frame_dirs[label] = cam_dir

    for frame_idx, traj_idx in enumerate(traj_indices):
        q = trajectory.position[traj_idx]
        data.qpos[layout.arm_qpos] = q
        mujoco.mj_forward(model, data)

        if config.multi_camera:
            tiles = []
            for cam_idx, cam in enumerate(cameras):
                tile = _render_single_view(
                    renderer, model, data, cam, config.show_ee_frame, config.axis_length
                )
                tiles.append(tile)
                if config.save_frames:
                    name = GRID_CAMERAS[cam_idx][0]
                    iio.imwrite(str(frame_dirs[name] / f"{frame_idx:04d}.png"), tile)
            top = np.concatenate([tiles[0], tiles[1]], axis=1)
            bottom = np.concatenate([tiles[2], tiles[3]], axis=1)
            grid = np.concatenate([top, bottom], axis=0)
            frames.append(grid)
        else:
            image = _render_single_view(
                renderer, model, data, config.camera, config.show_ee_frame, config.axis_length
            )
            frames.append(image)
            if config.save_frames:
                label = config.camera or "default"
                iio.imwrite(str(frame_dirs[label] / f"{frame_idx:04d}.png"), image)

        if (frame_idx + 1) % 100 == 0 or frame_idx == n_video_frames - 1:
            t_traj = trajectory.time[traj_idx]
            print(f"  frame {frame_idx + 1}/{n_video_frames} (t={t_traj:.2f}s)")

    renderer.close()

    output_path = Path(config.output)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    video_array = np.stack(frames)
    iio.imwrite(str(output_path), video_array, fps=video_fps, macro_block_size=1)
    print(f"\nVideo saved to {output_path} ({output_path.stat().st_size / 1024:.0f} KB)")


if __name__ == "__main__":
    main()
