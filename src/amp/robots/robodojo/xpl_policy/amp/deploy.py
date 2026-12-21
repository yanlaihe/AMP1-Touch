#
# For licensing see accompanying LICENSE file.
# Copyright (C) 2026 Apple Inc. All Rights Reserved.
#
"""AMP's in-sim loop: RoboDojo's EvalEnv calls eval_one_episode, which relays over AMP's bridge."""

from __future__ import annotations

HOLD_STEPS = 20000


def eval_one_episode(TASK_ENV, model_client=None):
    """One episode, driven by AMP's launcher over the bridge (XPolicyLab's hook)."""
    from amp.robots.robodojo import bridge as B

    link = B.connect_from_env()
    try:
        _run(TASK_ENV, link)
    finally:
        link.close()


def _run(TASK_ENV, link) -> None:
    from amp.robots.robodojo.hooks import instrumented

    with instrumented(TASK_ENV) as observed:
        _relay(observed, link)


def _relay(TASK_ENV, link) -> None:
    from amp.robots.robodojo import frames as F

    env = getattr(TASK_ENV, "env", None)
    trial = None
    if getattr(env,"task_name",None)=="coffee_station":
        trial = env.reward_manager.trials[0]
        if not hasattr(trial,"begin_verification"):
            trial = None
    last = None
    if trial is not None:
        env.step_lim += 13  # model horizon remains unchanged
    while True:
        obs = TASK_ENV.get_obs()
        link.send({"type": "obs", "obs": obs})
        message = link.recv_skipping_keepalives()
        kind = message.get("type")
        if kind == "stop":
            return
        if kind == "hold":
            if trial is None:
                hold_until_end(TASK_ENV, obs, F.hold_action)
            else:
                trial.begin_verification()
                env.step_lim = env.take_action_cnt[0]+13
                if last is None:
                    last = F.hold_action(obs)
                for j in range(13):
                    if TASK_ENV.is_episode_end():
                        raise RuntimeError("incomplete stability validation")
                    TASK_ENV.take_action(last)
                    if j < 12:
                        TASK_ENV.get_obs()
                if trial.checks != 13 or not TASK_ENV.is_episode_end():
                    raise RuntimeError("verification count mismatch")
            link.send({"type": "end", "obs": TASK_ENV.get_obs()})
            return
        if kind != "act":
            raise ValueError(f"[amp.deploy] the launcher sent {kind!r}, not act, hold or stop")
        last = message["action"]
        TASK_ENV.take_action(last)
        if TASK_ENV.is_episode_end():
            link.send({"type": "end", "obs": TASK_ENV.get_obs()})
            return


def hold_until_end(TASK_ENV, obs, hold_action, max_steps: int = HOLD_STEPS) -> int:
    """Repeat the hold action until RoboDojo ends the episode; the steps it took."""
    for step in range(max_steps):
        if TASK_ENV.is_episode_end():
            return step
        TASK_ENV.take_action(hold_action(obs))
        obs = TASK_ENV.get_obs()
    raise RuntimeError(f"[amp.deploy] the episode did not end within {max_steps} hold steps")
