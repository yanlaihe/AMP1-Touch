#
# For licensing see accompanying LICENSE file.
# Copyright (C) 2026 Apple Inc. All Rights Reserved.
#
"""Point-force superposition; physical vectors retain their right-handed axes."""
import numpy as np

from .config import TactileConfig

# Shapes are completed from configuration by channel_shapes().
PAD_UNITS = {
    "wrench_pad": "N,N,N,N*m,N*m,N*m", "pressure": "N/cell",
    "shear_field": "N/cell", "indentation": "m", "marker_disp": "m",
    "contact_points": "m,m,m,N,N,N,m,bool,bool", "contact_count": "count",
    "contact_truncated": "count", "off_face_force": "N", "pad_pose": "m,rotation",
    "pad_to_tcp": "m,rotation",
}
GLOBAL_UNITS = {
    "wrist_wrench_tcp": "N,N,N,N*m,N*m,N*m",
    "wrist_joint_wrench": "N,N,N,N*m,N*m,N*m", "tcp_pose": "m,rotation",
    "gripper_opening": "m", "gripper_velocity": "m/s", "gripper_drive_force": "N",
}
PAD_COORDINATES = "pad u,v,n; force n is compression-positive; moment is right-handed"
TCP_COORDINATES = "TCP right-handed Cartesian force and moment, about TCP origin"


def channel_shapes(config: TactileConfig) -> dict:
    return {
        "wrench_pad": (6,), "pressure": config.grid_shape,
        "shear_field": (*config.grid_shape, 2), "indentation": config.grid_shape,
        "marker_disp": (*config.marker_shape, 2),
        "contact_points": (config.max_contacts, 9), "contact_count": (),
        "contact_truncated": (), "off_face_force": (3,), "pad_pose": (4, 4),
        "pad_to_tcp": (4, 4),
    }


def frame(value) -> np.ndarray | None:
    if value is None:
        return None
    result = np.asarray(value, dtype=float)
    if (result.shape != (4, 4) or not np.isfinite(result).all()
            or not np.allclose(result[3], [0, 0, 0, 1])
            or not np.allclose(result[:3, :3].T @ result[:3, :3], np.eye(3), atol=1e-6)
            or not np.isclose(np.linalg.det(result[:3, :3]), 1, atol=1e-6)):
        raise ValueError("expected a rigid 4x4 pose")
    return result


def tcp_frame(row: dict, config: TactileConfig) -> tuple:
    if row.get("tcp_frame") is not None:
        return frame(row["tcp_frame"]), row.get("tcp_source", "reported_tcp")
    frames = [frame(row.get("pad_frames", {}).get(key)) for key in config.wrist_pads]
    if any(x is None for x in frames):
        return None, "missing_tcp_and_pair_frames"
    result = frames[0].copy()
    result[:3, 3] = (frames[0][:3, 3] + frames[1][:3, 3]) / 2
    return result, "virtual_tcp_pair_midpoint_first_pad_axes"


def _kernel(grid: np.ndarray, position: np.ndarray, sigma: float, mask: np.ndarray | None = None) -> np.ndarray:
    exponent = -np.sum((grid - position[:2]) ** 2, axis=-1) / (2 * sigma ** 2)
    if mask is not None:
        exponent = np.where(mask, exponent, -np.inf)
    weights = np.exp(exponent - exponent.max())
    return weights / weights.sum()


def _matches(contact: dict, key: str) -> int | None:
    body = "/robot0/" if key.startswith(("left/", "left_hand.")) else "/robot1/"
    suffix = "/" + key.replace(".", "/").split("/")[1] + "/InsertTubePad"
    for index, shape in enumerate(contact.get("shapes", [])):
        if body in shape and shape.endswith(suffix):
            return 1 if index == 0 else -1
    return None


def compute_pad(row: dict, key: str, config: TactileConfig) -> dict:
    shapes = channel_shapes(config)
    signal_names = set(shapes) - {"pad_pose", "pad_to_tcp"}
    values = {name: np.full(shape, np.nan) for name, shape in shapes.items()}
    valid = dict.fromkeys(shapes, False)
    reason = dict.fromkeys(shapes, "no_contact_report")
    result = {"values": values, "valid": valid, "reason": reason,
              "torque_anchor_position": "unavailable"}
    pose = frame(row.get("pad_frames", {}).get(key))
    if pose is None:
        reason.update(dict.fromkeys(shapes, "missing_pad_frame"))
        if row.get("contact_report_received") is False:
            reason.update(dict.fromkeys(signal_names, "contact_report_not_received"))
        return result
    values["pad_pose"] = pose
    valid["pad_pose"], reason["pad_pose"] = True, ""
    hand = key.split(".")[0] if "." in key else key.split("/")[0] + "_hand"
    tcp = frame(row["tcp_frames"].get(hand)) if "tcp_frames" in row else tcp_frame(row, config)[0]
    if tcp is not None:
        values["pad_to_tcp"] = np.linalg.inv(tcp) @ pose
        valid["pad_to_tcp"], reason["pad_to_tcp"] = True, ""
    else:
        reason["pad_to_tcp"] = "missing_tcp_frame"
    # Legacy logs omit this field and retain the manifest's zero_when_no_header
    # assumption. An explicitly missing callback is never evidence of zero force.
    if row.get("contact_report_received") is False:
        reason.update(dict.fromkeys(signal_names, "contact_report_not_received"))
        return result
    contacts = row.get("contacts")
    if isinstance(contacts, list) and any("error" in c for c in contacts):
        reason.update(dict.fromkeys(signal_names, "contact_callback_error"))
        return result
    if not isinstance(contacts, list) or row.get("contact_report_enabled") is False:
        return result
    shape_path = row.get("pad_shapes", {}).get(key)
    matches = [(c, (1 if c["shapes"].index(shape_path) == 0 else -1)
                if shape_path and shape_path in c.get("shapes", []) else
                _matches(c, key) if not shape_path else None)
               for c in contacts]
    matches = [(c, sign) for c, sign in matches if sign is not None]
    if not matches:
        if config.zero_when_no_header:
            for name in signal_names - {"contact_points"}:
                values[name] = np.zeros(shapes[name])
            valid.update(dict.fromkeys(signal_names, True))
            reason.update(dict.fromkeys(signal_names, "no_contact"))
            result["torque_anchor_position"] = "no_contact"
        return result
    entries = []
    incomplete = False
    approximated = False
    rotation, origin = pose[:3, :3], pose[:3, 3]
    for contact, sign in matches:
        points = contact.get("points", [])
        anchors = contact.get("friction_anchors")
        if not points or not anchors:
            incomplete = True
        # Historical fallback uses normal-compression impulse weights, then
        # impulse magnitude if all normal projections vanish.
        weights = np.array([max(0., -np.dot(p["impulse"], rotation[:, 2]) * sign)
                            for p in points])
        if len(points) and weights.sum() <= 0:
            weights = np.array([np.linalg.norm(p["impulse"]) for p in points])
        fallback = (np.average([p["position"] for p in points], axis=0, weights=weights)
                    if len(points) and weights.sum() > 0 else None)
        for anchor, collection in ((False, points), (True, anchors or [])):
            for point in collection:
                position = point.get("position")
                if anchor and position is None:
                    position, approximated = fallback, True
                if position is None:
                    incomplete = True
                    continue
                local = (np.asarray(position) - origin) @ rotation
                force = np.asarray(point["impulse"]) @ rotation * sign / row["dt"]
                if not np.isfinite(local).all() or not np.isfinite(force).all():
                    raise ValueError("nonfinite contact position or impulse")
                entries.append((local, force, point.get("separation", np.nan),
                                config.on_face(local), anchor))
    result["torque_anchor_position"] = "approximated" if approximated else "reported"
    if incomplete:
        reason.update(dict.fromkeys(signal_names, "incomplete_force_report"))
        return result
    force = np.zeros(3)
    moment = np.zeros(3)
    pressure = np.zeros(config.grid_shape)
    shear = np.zeros((*config.grid_shape, 2))
    marker = np.zeros((*config.marker_shape, 2))
    off_face = np.zeros(3)
    points_array = np.full((config.max_contacts, 9), np.nan)
    grid = config.grid()
    face_mask = np.array([config.on_face(np.r_[uv, 0.]) for uv in grid.reshape(-1, 2)]).reshape(config.grid_shape)
    for index, (position, applied, separation, on_face, anchor) in enumerate(entries):
        force += applied
        moment += np.cross(position, applied)
        reported = applied * [1, 1, -1]
        if on_face:
            kernel = _kernel(grid, position, config.sigma_m, face_mask)
            pressure += kernel * reported[2]
            shear += kernel[..., None] * applied[:2]
            marker += (_kernel(config.grid(True), position, config.sigma_m)[..., None]
                       * applied[:2] / config.shear_stiffness_n_per_m)
        else:
            off_face += reported
        if index < config.max_contacts:
            points_array[index] = [*position, *reported, separation, on_face, anchor]
    values.update(wrench_pad=np.r_[force * [1, 1, -1], moment], pressure=pressure,
                  shear_field=shear, indentation=pressure / config.normal_stiffness_n_per_m,
                  marker_disp=marker, off_face_force=off_face, contact_points=points_array,
                  contact_count=np.asarray(len(entries)),
                  contact_truncated=np.asarray(max(0, len(entries) - config.max_contacts)))
    valid.update(dict.fromkeys(signal_names, True))
    reason.update(dict.fromkeys(signal_names, ""))
    if approximated:
        for name in ("wrench_pad", "pressure", "shear_field", "indentation",
                     "marker_disp", "contact_points", "off_face_force"):
            reason[name] = "anchor_position_approximated"
    return result


def compute_step(row: dict, config: TactileConfig | None = None) -> dict:
    """Compute one physical row without mutating its original report."""
    config = config or TactileConfig()
    if not np.isfinite(row["dt"]) or row["dt"] <= 0:
        raise ValueError("dt must be finite and positive")
    pads = {key: compute_pad(row, key, config) for key in config.pads}
    tcp, tcp_source = tcp_frame(row, config)
    values = {"tcp_pose": tcp if tcp is not None else np.full((4, 4), np.nan)}
    reasons = {"tcp_pose": "" if tcp is not None else tcp_source}
    wrist = np.zeros(6)
    wrist_valid = tcp is not None and all(pads[k]["valid"]["wrench_pad"] for k in config.wrist_pads)
    if wrist_valid:
        for key in config.wrist_pads:
            transform = pads[key]["values"]["pad_to_tcp"]
            wrench = pads[key]["values"]["wrench_pad"]
            force = transform[:3, :3] @ (wrench[:3] * [1, 1, -1])
            moment = transform[:3, :3] @ wrench[3:] + np.cross(transform[:3, 3], force)
            wrist += np.r_[force, moment]
    values["wrist_wrench_tcp"] = wrist if wrist_valid else np.full(6, np.nan)
    reasons["wrist_wrench_tcp"] = "" if wrist_valid else "missing_pair_wrench_or_tcp"
    if row.get("contact_report_received") is False:
        reasons["wrist_wrench_tcp"] = "contact_report_not_received"
    if wrist_valid and any(pads[k]["torque_anchor_position"] == "approximated" for k in config.wrist_pads):
        reasons["wrist_wrench_tcp"] = "anchor_position_approximated"
    for name, shape in (("wrist_joint_wrench", (6,)), ("gripper_opening", ()),
                        ("gripper_velocity", ()), ("gripper_drive_force", ())):
        value = row.get(name)
        values[name] = np.asarray(value, dtype=float) if value is not None else np.full(shape, np.nan)
        if values[name].shape != shape:
            raise ValueError(f"invalid {name} shape")
        reasons[name] = "" if np.isfinite(values[name]).all() else "not_reported"
    return {"step": row["step"], "time_s": row["time_s"], "dt": row["dt"],
            "phase": row.get("phase", ""), "pads": pads, "values": values,
            "valid": {k: bool(np.isfinite(v).all()) for k, v in values.items()},
            "reason": reasons, "tcp_source": tcp_source,
            "joint_positions": row.get("joint_positions", {}),
            "gt": {k: v for k, v in row.items() if k.startswith("gt_")}}
