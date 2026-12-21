#
# For licensing see accompanying LICENSE file.
# Copyright (C) 2026 Apple Inc. All Rights Reserved.
#
"""Raw numpy physics samples as per-pad transport frames, without JSON array conversion."""

import numpy as np

from amp.contracts.tactile import TEMPORAL, SPATIAL, TactileFrame


def frames_from_samples(samples, pads, sim_time):
    samples = samples[-10:]
    if not samples:
        return {p: TactileFrame(reason="no_physics_samples") for p in pads}
    result = {}
    for pad in pads:
        last = samples[-1]["pads"][pad]
        arrays = {"t_rel_s": np.asarray([s["time_s"] - sim_time for s in samples], np.float32),
                  "sample_steps": np.asarray([s["step"] for s in samples], np.int64),
                  "sample_dt_s": np.asarray([s["dt"] for s in samples], np.float32)}
        valid = {}
        notes = []
        for key in {**TEMPORAL, **SPATIAL}:
            if key == "wrist_wrench_tcp":
                # Each pair is expressed about its own hand's TCP.
                pair = [p for p in pads if p.split(".")[0] == pad.split(".")[0]]
                values, masks = [], []
                for s in samples:
                    ok = all(s["pads"][p]["valid"]["wrench_pad"] and
                             s["pads"][p]["valid"]["pad_to_tcp"] for p in pair)
                    wrench = np.zeros(6)
                    for p in pair:
                        values_p = s["pads"][p]["values"]
                        T, w = values_p["pad_to_tcp"], values_p["wrench_pad"]
                        force = T[:3, :3] @ (w[:3] * [1, 1, -1])
                        wrench += np.r_[force, T[:3, :3] @ w[3:] + np.cross(T[:3, 3], force)]
                    values.append(wrench if ok else np.full(6, np.nan))
                    masks.append(ok)
            elif key in TEMPORAL:
                values = [s["pads"][pad]["values"][key] for s in samples]
                masks = [s["pads"][pad]["valid"][key] for s in samples]
            else:
                values, masks = last["values"][key], last["valid"][key]
            arrays[key], valid[key] = np.asarray(values, np.float32), np.asarray(masks, bool)
            notes.extend(s["pads"][pad]["reason"].get(key, "") for s in samples)
        T = last["values"]["pad_to_tcp"] if last["valid"]["pad_to_tcp"] else None
        result[pad] = TactileFrame(any(bool(np.any(m)) for m in valid.values()),
                                   "; ".join(dict.fromkeys(n for n in notes if n)) or None,
                                   None if T is None else np.asarray(T, np.float32), arrays, valid)
    return result
