"""Exercise the real AMP1 kernel, including its locked-down filesystem and network relay."""

import json
import os
import shutil
import sys
from pathlib import Path

from examples.coffee.rig import HARNESS

from amp.contracts.eval import EPISODE_FILE
from amp.kernel.kernel import Kernel


def kernel(rig):
    out = rig.out / "agent"
    out.mkdir()
    sdk = out / "sdk"
    shutil.copytree(
        HARNESS / "_sdk_amp1_basic/robolab_harness",
        sdk / "robolab_harness",
        ignore=shutil.ignore_patterns("*.pyc", "__pycache__"),
    )
    (out / EPISODE_FILE).write_text(
        json.dumps(
            dict(
                token=rig.ep.token,
                gateway=rig.gwurl,
                episode_id=rig.ep.episode_id,
                instruction="offline",
            )
        )
    )
    k = Kernel(
        out,
        python=Path(sys.executable),
        sdk_dir=sdk,
        gateway_port=int(rig.gwurl.rsplit(":", 1)[1]),
        bootstrap="from robolab_harness import control as rh\nep=rh.Episode.from_file(EPISODE_FILE)",
    )
    k.set_action_recovery(lambda aid: False, lambda event: None, lambda session: True)
    k.start(30)
    rig.callback(k.close)
    return k
