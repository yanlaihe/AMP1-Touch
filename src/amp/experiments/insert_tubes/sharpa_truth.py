"""Private optical-prim and raster measurements for the model-free interface check."""
import numpy as np

from amp.experiments.insert_tubes.runtime import EpisodeRecorder
from amp.experiments.robodojo.recorder import array, write_json
from amp.harnesses._sdk_amp1_basic.robolab_harness.geometry import Camera
from amp.robots.robodojo.frames import GL_TO_CV, T_ROOT_WORLD


def compare_projection(points, view, projection, raw, resolution):
    """Project the same world landmarks through the renderer and the calibrated SDK path."""
    width, height = resolution
    homogeneous = np.c_[points, np.ones(len(points))]
    optical = homogeneous @ view.T
    clip = (optical * [1, -1, -1, 1]) @ projection
    uv = (1 + clip[:, :2] / clip[:, 3:]) * [width / 2, height / 2]
    camera = Camera("audit", width, height, raw["intrinsic_matrix"],
                    T_ROOT_WORLD @ raw["extrinsic_matrix"] @ GL_TO_CV)
    sdk_uv, z = camera.project((homogeneous @ T_ROOT_WORLD.T)[:, :3])
    visible = ((optical[:, 2] > 0) & (uv >= 0).all(axis=1) & (uv < [width, height]).all(axis=1))
    return {"truth_uv": uv, "sdk_uv": sdk_uv, "optical_z": optical[:, 2], "sdk_z": z,
            "inside_image": visible, "error_px": np.linalg.norm(sdk_uv - uv, axis=1)}


class InterfaceMixin:
    """Projection records for the model-free interface check; the recorder names its landmarks."""

    def observe(self, obs):
        if self.control in (0, 150, 300) and self.last_recorded != self.control:
            self.record_projection(obs)
        super().observe(obs)

    def record_projection(self, obs):
        from omni.replicator.core.ogn.python.impl.nodes.OgnCameraRelativePosition import get_projection_matrix

        objects = self.object_states()
        labels = self.projection_labels()
        points = np.stack([np.asarray(objects[label]["pose"])[:3, 3] for label in labels])
        manager = self.env.camera_manager
        report = {}
        for i, name in enumerate(manager.camera_names[0]):
            cam = manager.cameras[0][i]
            width, height = cam.get_resolution()
            fov = 2 * np.arctan(cam.get_horizontal_aperture() / (2 * cam.get_focal_length()))
            # Replicator renders square pixels from the horizontal FOV and raster aspect.
            # The USD vertical film aperture need not match the render product's aspect.
            proj = get_projection_matrix(fov, width / height, *cam.get_clipping_range())
            view = array(cam.get_view_matrix_ros(device="cpu"))
            raw = obs["vision"][name]
            comparison = compare_projection(points, view, proj, raw, (width, height))
            np.savez_compressed(self.out / f"raster-depth-{self.control}-{name}.npz", depth=raw["depth"])
            report[name] = {"projection": proj, "view_ros": view, **comparison,
                            "resolution": list(raw["color"].shape[:2]),
                            "vertical_film_aperture": cam.get_vertical_aperture(),
                            "horizontal_film_aperture": cam.get_horizontal_aperture(),
                            "link_K": raw["intrinsic_matrix"], "link_T_world_gl": raw["extrinsic_matrix"]}
        write_json(self.out / f"camera-truth-{self.control}.json",
                   {"labels": labels, "points_world": points, "cameras": report})


class InterfaceRecorder(InterfaceMixin, EpisodeRecorder):
    def projection_labels(self):
        return [*self.tubes, "slot"]


def compare_objects(sample, states):
    """Compare SDK objects in root to the recorded boxes, after the robot has finished."""
    from scipy.optimize import linear_sum_assignment
    from scipy.spatial.distance import cdist

    boxes = {}
    for name, state in states.items():
        pose = T_ROOT_WORLD @ np.asarray(state["pose"])
        corners = np.asarray(state["bbox_local"]) @ pose[:3, :3].T + pose[:3, 3]
        boxes[name] = corners.min(axis=0), corners.max(axis=0)
    labels = tuple(k for k in ("tube0", "tube1", "tube2", "slot", "cube1") if k in states)
    centers = [np.mean(boxes[k], axis=0) for k in labels]
    objects = sample["objects"]
    found = np.array([o["centroid"] for o in objects]).reshape(-1, 3)
    rows, cols = linear_sum_assignment(cdist(centers, found))
    matches = {}
    for i, j in zip(rows, cols):
        label, obj = labels[i], objects[j]
        lo, hi = boxes[label]
        matches[label] = {**obj, "truth_box_center": centers[i], "truth_size": hi - lo,
                          "center_error_m": np.linalg.norm(found[j] - centers[i]),
                          "size_error_m": np.asarray(obj["size"]) - (hi - lo)}

    # The separate camera stand is visible scene geometry, with no arm articulation.
    lo, hi = boxes["camera_stand"]
    extras = {o["id"]: bool(np.all((lo <= found[i]) & (found[i] <= hi)))
              for i, o in enumerate(objects) if i not in cols}
    # Allow partial views while requiring a distinct, substantial component
    # for each physical item and bounding the root-frame center error.
    passed = len(matches) == len(labels) and all(extras.values()) and all(
        m["center_error_m"] < .05 and max(m["size"]) > .5 * max(m["truth_size"])
        and max(m["size"]) < 1.5 * max(m["truth_size"]) for m in matches.values())
    return {"step": sample["step"], "passed": passed, "matches": matches,
            "other_centroids_inside_camera_stand": extras}


def check_self_filter(embodiment, state):
    """Test the frame's posed mesh vertices against their own link spheres before inflation."""
    from amp.perception.cloud import remove_robot
    from amp.robots.robodojo.frames import ARM_KEY, GRIPPER_KEY, root_pose

    emb = embodiment.with_groups({})
    arms = [e.arm for e in emb.spec.end_effectors]
    single = "arm_joint_state" in state
    joints = {a: state["arm_joint_state" if single else ARM_KEY[a]] for a in arms}
    q = np.concatenate(list(joints.values()))
    emb.pose_hands({e.name: state["ee_joint_state" if single else GRIPPER_KEY[e.arm]] for e in emb.spec.end_effectors})
    poses = emb.link_poses(q)
    covered = {}
    for arm in arms:
        model = emb.spheres(arm)
        centers, radii, indices = model.world(joints[arm])
        for link in emb.description.links:
            if (not single and not link.name.startswith(arm + "_")) or not link.meshes:
                continue
            T = poses[link.name]
            verts = np.vstack([emb.blobs["verts/" + mesh] for mesh in link.meshes])
            pts = verts @ T[:3, :3].T + T[:3, 3]
            mask = indices == model.link_names.index(link.name)
            left = remove_robot(pts, (centers[mask], radii[mask]), 1e-7)
            covered[link.name] = {"vertices": len(pts), "uncovered": int(left.sum())}
    # URDF fingertip frames have no surface. Compare them to the independent
    # sim rigid-body readings; each corresponding elastomer has a surface above.
    tips = {link: float(np.linalg.norm(poses[link][:3, 3] - root_pose(pose)[0]))
            for link, pose in state["tip_poses"].items()}
    return {"mesh_links": covered, "tip_position_error_m": tips,
            "passed": all(v["uncovered"] == 0 for v in covered.values())
                      and len(tips) == 5 * len(arms) and max(tips.values()) < .005}
