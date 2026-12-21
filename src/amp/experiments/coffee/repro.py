"""Bounded operator snapshot. Do not serialize environments or credential files."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
from amp.contracts.feedback import binding

def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()

def repository(path):
    def git(*args):
        return subprocess.check_output(["git","-C",str(path),*args],text=True).strip()
    return {"branch":git("branch","--show-current"),"head":git("rev-parse","HEAD"),
            "changes":git("status","--porcelain","--untracked-files=no"),
            "tracked_diff_sha256":hashlib.sha256(git("diff","HEAD","--binary").encode()).hexdigest()}

def snapshot(root, runtime, a, profile, arm):
    from amp.agents.coffee_control import cv1_prompt, REFERENCE
    from amp.agents.prompt import system_text
    from amp.harnesses import registry
    from amp.robot_server.task_notes import with_recipe
    from amp.robots.robodojo.sharpa_w01 import robodojo_franka_sharpa_right
    cfg=binding()
    spec=registry.load(cfg.harness)
    revised=os.getenv("AMP_CV11")=="1"
    from amp.agents.coffee_control import cv11_prompt
    system=(cv11_prompt if revised else cv1_prompt)(system_text(spec.prompt_overrides.get(arm.prompt,arm.prompt),
                                 registry.reference_text(spec))+"\n"+REFERENCE)
    instruction=json.loads((runtime/"task/RoboDojo/config/coffee_station.yml").read_text().split("instruction:",1)[1])
    task=with_recipe(instruction,a.task,cfg.harness)
    if any(s in system+task for s in ('["held"]','only the top cup','write your own stateful tactile','5 mm above the highest')):
        raise ValueError("contradictory visible text")
    expected=("ep.preview_controller", "Separate measurements from estimates", "Consider inspecting","Look at the cameras","at least two cameras") if revised else ("Consider using tactile","Use visual observations","at least two cameras")
    if not all(s in system for s in expected):
        raise ValueError("missing guidance")
    paths=["coffee_root/out/validated/cup_config.json","env_cfg/camera/coffee_franka_rgbd.yml",
           "env_cfg/robot/coffee_franka_sharpa.yml","env_cfg/sim/sim_config.yml",
           "scripts/coffee_franka/worktop.json","scripts/coffee_franka/coffee_poses.json",
           "Assets/Robots/franka_sharpa_right/mount.json","env_cfg/coffee_franka_sharpa.yml"]
    sensors=Path(os.environ['AMP_SHARPA_EXTERNAL'])/'sharpa-tactile-sensor-assets/wave_01'
    import ast
    tree = ast.parse((runtime/"task/RoboDojo/tasks/coffee_v1.py").read_text())
    version, = [ast.literal_eval(n.value) for n in tree.body if isinstance(n,ast.Assign)
                and any(isinstance(t,ast.Name) and t.id=="SCORE_VERSION" for t in n.targets)]
    extras={}
    if revised:
        extras=dict(history_steps=cfg.history_steps,history_page=cfg.history_page,geometry=digest(Path(os.environ["AMP_W01_GEOMETRY"])),
                    calibration=json.loads((root/"tools/coffee/cv11/calibration.json").read_text()))
    return dict(**extras,version="C-v1.6" if revised else "C-v1.0",score_version=version,task_name=a.task,seed=0,
                amp=repository(root),simulation=repository(runtime),
                system=system,instruction=task,model=a.model,reasoning=a.reasoning,
                api=profile["c2_api"],wall_s=a.wall_s,transient_retries_per_turn=5,episode_retries=0,
                budget=cfg.horizon,control_hz=cfg.control_hz,force_hz=cfg.control_hz*cfg.samples,
                default_window=8,max_window=16,verification=13,
                robot=robodojo_franka_sharpa_right(tactile=True).to_dict(),
                configs={s:(runtime/s).read_text() for s in paths},
                sensor_assets={p.name:digest(p) for p in sensors.glob('*.npy')},
                assets_and_sim_code=profile["upstream_files"],sources=profile["sources"])

def compare(a,b,path=""):
    if isinstance(a,dict) and isinstance(b,dict):
        return [v for k in sorted(set(a)|set(b)) for v in
                (compare(a[k],b[k],path+"/"+k) if k in a and k in b else [path+"/"+k])]
    return [] if a==b else [path]
