"""
lead.py — LEAD (TransFuser / py123d) as a yes-carla-can driving model
=====================================================================

Adapter around a LEAD vision-only TransFuser checkpoint (e.g. from
``ln2697/transfuser-carla-123d``). The LEAD package is imported either from
the active Python environment (``pip install -e .``) or from an external
checkout pointed to by ``code_dir`` / ``$LEAD_CODE_DIR``.

Inputs (from the decision engine's Observation)
- cameras matching ``policy.input_cameras`` in stitch order (left -> right):
  resized to each camera's calibration resolution and JPEG round-tripped at
  ``lead_config.evaluation.inference.jpeg_quality``
- speed (m/s) from CAN
- route target point in the ego frame (x forward, y right)

Output: ``DriveCommand(throttle, steer, brake)`` produced by LEAD's
``PathSpeedTracker`` / ``WaypointTracker`` (identical to ``TransfuserAgent``),
which the decision engine then encodes onto the CAN bus.

Config (``--model-config``):
  code_dir          LEAD repository checkout (optional if installed; default: $LEAD_CODE_DIR)
  ckpt              Checkpoint directory containing ``config.yaml`` and ``model*.pth``
                    (default: $LEAD_CKPT)
  device            CUDA device string, e.g. ``cuda:0`` (default: ``cuda:0``)
  cameras           Tuple/list of camera rig names matching ``policy.input_cameras`` order
                    (default: ``("left", "front", "right")`` when 3 cameras, or
                    ``("rgb_1", ..., "rgb_N")``)
  town              Map name metadata (default: ``"Town10HD"``)
  command_timeout   Seconds before a command expires in the decision engine (default: 0.2)

Self-check:  python -m autonomy.models.lead --self-check
"""
from __future__ import annotations

import os
import sys
import time
import typing

import cv2
import numpy as np

from autonomy.interfaces import DriveCommand, DrivingModel, ModelSpec, Observation
from autonomy.registry import register


def _ensure_lead_importable(code_dir: str) -> None:
    """Add ``code_dir/src`` (or ``code_dir``) to ``sys.path`` if needed."""
    if code_dir:
        src_dir = os.path.join(code_dir, "src")
        target = src_dir if os.path.isdir(os.path.join(src_dir, "lead")) else code_dir
        if target not in sys.path:
            sys.path.insert(0, target)
    try:
        import lead  # noqa: F401
    except ImportError as exc:
        raise ImportError(
            "Could not import 'lead'. Install the LEAD repository in this environment "
            "(pip install -e /path/to/lead) or set LEAD_CODE_DIR=/path/to/lead."
        ) from exc


def _load_lead(code_dir: str, ckpt_dir: str, device_str: str):
    """Load LeadConfig and PolicyRunner from a LEAD checkpoint directory."""
    import torch
    import yaml

    _ensure_lead_importable(code_dir)

    from lead.config import load_lead_config
    from lead.evaluation.inference.policy_runner import PolicyRunner

    if not ckpt_dir:
        raise FileNotFoundError(
            "LEAD_CKPT is not set (and no ckpt in --model-config): export "
            "LEAD_CKPT=/path/to/checkpoint_dir, or start with ./1_up_environment.sh --lead"
        )
    config_path = os.path.join(ckpt_dir, "config.yaml")
    if not os.path.isfile(config_path):
        raise FileNotFoundError(
            f"LEAD config.yaml not found in checkpoint directory '{ckpt_dir}'"
        )

    with open(config_path, encoding="utf-8") as f:
        stored_config = yaml.safe_load(f)
    stored_config.pop("evaluation", None)
    lead_config = load_lead_config(
        loaded_config=stored_config,
        raise_on_unknown_key=False,
    )

    device = torch.device(device_str)
    if device.type != "cuda" or not torch.cuda.is_available():
        raise RuntimeError(
            f"LEAD PolicyRunner requires a CUDA device, got '{device_str}' "
            f"(torch.cuda.is_available()={torch.cuda.is_available()})."
        )

    runner = PolicyRunner(
        lead_config=lead_config,
        model_path=ckpt_dir,
        device=device,
    )
    return lead_config, runner, device


class LEADModel(DrivingModel):
    name = "lead"

    def __init__(
        self,
        code_dir: str | None = None,
        ckpt: str | None = None,
        device: str | None = None,
        cameras: tuple[str, ...] | list[str] | None = None,
        town: str = "Town10HD",
        command_timeout: float = 0.2,
    ):
        t0 = time.time()
        code_dir = code_dir or os.environ.get("LEAD_CODE_DIR", "")
        code_dir = os.path.abspath(os.path.expanduser(code_dir)) if code_dir else ""
        ckpt_dir = ckpt or os.environ.get("LEAD_CKPT", "")
        ckpt_dir = os.path.abspath(os.path.expanduser(ckpt_dir)) if ckpt_dir else ""
        device_str = device or "cuda:0"

        self.lead_config, self.policy_runner, self.device = _load_lead(
            code_dir, ckpt_dir, device_str
        )
        self.policy = self.policy_runner.policy
        self.town = town

        from lead.api.py123d_log_api import (
            CARLA_LINCOLN_MKZ_2020_METADATA,
            LEAD_INDEX_BY_CAMERA_ID,
        )
        from lead.common import carla_to_123d

        self._ego_metadata = CARLA_LINCOLN_MKZ_2020_METADATA
        self._camera_ids = list(self.policy.input_cameras)
        self._camera_metadatas = carla_to_123d.build_pinhole_camera_metadatas(
            self.lead_config.expert,
            self._ego_metadata,
            perturbation_translation=0.0,
            perturbation_rotation=0.0,
        )

        if cameras is not None:
            self.cameras = tuple(cameras)
        else:
            self.cameras = tuple(
                f"rgb_{LEAD_INDEX_BY_CAMERA_ID[cid]}" for cid in self._camera_ids
            )

        if len(self.cameras) != len(self._camera_ids):
            raise ValueError(
                f"LEAD policy expects {len(self._camera_ids)} cameras "
                f"({self._camera_ids}), but got {len(self.cameras)}: {self.cameras}"
            )

        fps = float(self.lead_config.expert.simulation.carla_fps)
        self.spec = ModelSpec(
            cameras=self.cameras,
            rate_hz=fps,
            needs_ego=True,
            needs_route=True,
            command_timeout=float(command_timeout),
        )

        self._step = -1
        self.last: dict[str, typing.Any] = {}
        self._init_trackers()

        print(
            f"[LEAD] loaded {os.path.basename(ckpt_dir)} on {self.device} in "
            f"{time.time() - t0:.1f} s (cameras={self.cameras}, rate={fps:.0f} Hz)"
        )

    def _init_trackers(self) -> None:
        from lead.evaluation.inference.trackers import PathSpeedTracker, WaypointTracker

        self.waypoint_tracker = WaypointTracker(self.lead_config)
        self.path_speed_tracker = PathSpeedTracker(self.lead_config)

    def reset(self) -> None:
        self._step = -1
        self._init_trackers()

    def _build_cameras(self, obs: Observation, timestamp):
        from py123d.datatypes.sensors.base_camera import Camera

        quality = int(self.lead_config.evaluation.inference.jpeg_quality)
        cameras = []
        for cam_name, cam_id in zip(self.cameras, self._camera_ids):
            metadata = self._camera_metadatas[cam_id]
            img = obs.cameras[cam_name].image  # RGB uint8 from yes-carla-can
            if img.shape[0] != metadata.height or img.shape[1] != metadata.width:
                img = cv2.resize(img, (metadata.width, metadata.height))
            _, encoded = cv2.imencode(
                ".jpg",
                img,
                [int(cv2.IMWRITE_JPEG_QUALITY), quality],
            )
            decoded = cv2.imdecode(encoded, cv2.IMREAD_COLOR)
            cameras.append(
                Camera(
                    metadata=metadata,
                    image=decoded,
                    camera_to_global_se3=metadata.camera_to_imu_se3,
                    timestamp=timestamp,
                )
            )
        return cameras

    def _build_scene_data(self, obs: Observation):
        from py123d.datatypes import DynamicStateSE3, EgoStateSE3, Timestamp
        from py123d.datatypes.metadata.log_metadata import LogMetadata
        from py123d.geometry import PoseSE3, Vector3D

        from lead.api.scene_data import SceneData

        fps = float(self.lead_config.expert.simulation.carla_fps)
        timestamp = Timestamp.from_us(round(max(self._step, 0) * 1e6 / fps))
        speed_ms = float(obs.ego.speed)
        tp = np.asarray(obs.route.target_point, dtype=np.float32)

        ego_state = EgoStateSE3.from_center(
            center_se3=PoseSE3.identity(),
            metadata=self._ego_metadata,
            timestamp=timestamp,
            dynamic_state_se3=DynamicStateSE3(
                velocity=Vector3D(x=speed_ms, y=0.0, z=0.0),
                acceleration=Vector3D(x=0.0, y=0.0, z=0.0),
                angular_velocity=Vector3D(x=0.0, y=0.0, z=0.0),
            ),
        )
        return SceneData(
            cameras=self._build_cameras(obs, timestamp),
            lidar_sweeps=None,
            radar_sweeps=None,
            ego_state=ego_state,
            log_metadata=LogMetadata(
                dataset=self.lead_config.expert.data_collection.py123d_dataset,
                split="",
                log_name="",
                location=self.town,
            ),
            past_ego_positions=None,
            past_ego_yaws=None,
            previous_target_point=tp,
            target_point=tp,
            next_target_point=tp,
        )

    def _post_process_target_speed(self, prediction):
        import torch

        if (
            prediction.target_speed_scalar is None
            or prediction.target_speed_distribution is None
        ):
            return None

        target_speed = prediction.target_speed_scalar.reshape(1, 1)
        target_speed_distribution = torch.softmax(
            prediction.target_speed_distribution.float(),
            dim=-1,
        )
        inf_cfg = self.lead_config.evaluation.inference
        if target_speed_distribution[0, 0] > inf_cfg.brake_threshold:
            target_speed = torch.zeros_like(target_speed)
        if inf_cfg.lower_target_speed:
            target_speed = target_speed * inf_cfg.lower_target_speed_factor
        return target_speed

    def _compute_control(self, prediction, features: dict[str, typing.Any]) -> DriveCommand:
        ego_speed = features["speed"].unsqueeze(1)
        target_speed = self._post_process_target_speed(prediction)

        route_steer = target_speed_throttle = target_speed_brake = None
        waypoints_steer = waypoints_throttle = waypoints_brake = None

        if prediction.route is not None and target_speed is not None:
            route_steer, target_speed_throttle, target_speed_brake = (
                self.path_speed_tracker.step(
                    prediction.route,
                    target_speed,
                    ego_speed,
                )
            )
        if prediction.future_waypoints is not None:
            waypoints_steer, waypoints_throttle, waypoints_brake = (
                self.waypoint_tracker.step(
                    prediction.future_waypoints,
                    ego_speed,
                )
            )

        inf_cfg = self.lead_config.evaluation.inference
        steer = route_steer if inf_cfg.steer_modality == "route" else waypoints_steer
        throttle = (
            target_speed_throttle
            if inf_cfg.throttle_modality == "target_speed"
            else waypoints_throttle
        )
        brake = (
            target_speed_brake
            if inf_cfg.brake_modality == "target_speed"
            else waypoints_brake
        )

        if steer is None or throttle is None or brake is None:
            raise ValueError(
                f"LEAD model did not predict required modalities "
                f"(steer={inf_cfg.steer_modality}, throttle={inf_cfg.throttle_modality}, "
                f"brake={inf_cfg.brake_modality})"
            )

        steer_f, throttle_f, brake_f = float(steer), float(throttle), float(brake)
        if brake_f > 0.0:
            throttle_f = 0.0
            if float(ego_speed.item()) < 0.01:
                steer_f = 0.0

        self.last = {
            "steer": steer_f,
            "throttle": throttle_f,
            "brake": brake_f,
            "target_speed": float(target_speed.item()) if target_speed is not None else None,
        }
        return DriveCommand(throttle=throttle_f, steer=steer_f, brake=brake_f).clipped()

    def step(self, obs: Observation) -> DriveCommand | None:
        if obs.route is None or obs.ego.speed is None:
            return None

        self._step += 1
        scene_data = self._build_scene_data(obs)
        features = self.policy.features_to_batch(
            self.policy.build_features(scene_data),
            self.device,
        )
        prediction = self.policy_runner.forward(features)
        return self._compute_control(prediction, features)

    def close(self) -> None:
        try:
            import torch

            del self.policy_runner
            del self.policy
            if self.device.type == "cuda":
                torch.cuda.empty_cache()
        except Exception:
            pass


@register("lead")
def _factory(config: dict) -> LEADModel:
    return LEADModel(**config)


def _self_check(argv=None) -> int:
    """Load the checkpoint and run a few inferences on synthetic inputs."""
    import argparse

    from autonomy.inputs.can_state import EgoState
    from autonomy.inputs.video import Frame
    from autonomy.interfaces import RouteInfo

    parser = argparse.ArgumentParser(description="LEAD adapter self-check")
    parser.add_argument("--self-check", action="store_true")
    parser.add_argument("--code-dir", default=None)
    parser.add_argument("--ckpt", default=None)
    parser.add_argument("--device", default=None)
    args = parser.parse_args(argv)

    model = LEADModel(code_dir=args.code_dir, ckpt=args.ckpt, device=args.device)
    rng = np.random.default_rng(0)
    frames = {
        c: Frame(image=rng.integers(0, 255, (384, 384, 3), dtype=np.uint8), timestamp=0.0, index=1)
        for c in model.cameras
    }
    obs = Observation(
        cameras=frames,
        ego=EgoState(lat=0.0, lon=0.0, compass=0.0, speed=0.0),
        route=RouteInfo(target_point=(20.0, 0.0), command=4),
    )
    model.reset()
    times = []
    cmd = None
    for _ in range(6):
        t0 = time.time()
        cmd = model.step(obs)
        times.append(time.time() - t0)
    ok = cmd is not None and all(np.isfinite([cmd.throttle, cmd.steer, cmd.brake]))
    print(
        f"[LEAD] self-check {'OK' if ok else 'FAILED'}: device {model.device}, "
        f"{1000 * float(np.median(times[1:])):.0f} ms per step, last command {cmd}"
    )
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(_self_check())

