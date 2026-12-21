"""Read-only replay of public controller inputs. No physics, gateway or action lease."""
import ctypes as ct
import errno
import json
import os
import select
import signal
import time

import numpy as np

from .control import Action, Feedback, Record, Stop, _SingleInput, frozen


def _isolate():
    # The kernel is already sandboxed. Give this short-lived copy only numeric
    # computation and the output pipe. In particular, no relay or filesystem.
    lib = ct.CDLL("libseccomp.so.2")
    lib.seccomp_init.restype = ct.c_void_p
    lib.seccomp_rule_add.argtypes = [ct.c_void_p, ct.c_uint32, ct.c_int, ct.c_uint]
    policy = ct.c_void_p(lib.seccomp_init(0x00050000 | errno.EPERM))
    if not policy:
        raise RuntimeError("cannot create preview isolation")
    for name in (b"write close exit exit_group brk mmap mremap munmap mprotect madvise "
                 b"futex sched_yield clock_gettime clock_nanosleep nanosleep gettimeofday "
                 b"getrandom getpid gettid rt_sigaction rt_sigprocmask rt_sigreturn "
                 b"sigaltstack sched_getaffinity getrusage").split():
        nr = lib.seccomp_syscall_resolve_name(name)
        if nr >= 0 and lib.seccomp_rule_add(policy, 0x7fff0000, nr, 0):
            raise RuntimeError("cannot configure preview isolation")
    if lib.seccomp_load(policy):
        raise RuntimeError("cannot enable preview isolation")


def _worker(fn, timeout=3.0):
    # Fork preserves notebook-defined classes, globals and immutable numpy
    # views without serializing closures or importing model code on the host.
    rd, wr = os.pipe()
    try:
        pid = os.fork()
    except BaseException:
        os.close(rd)
        os.close(wr)
        raise
    if not pid:
        try:
            os.dup2(wr, 3)
            os.closerange(4, os.sysconf("SC_OPEN_MAX"))
            null = os.open(os.devnull, os.O_WRONLY)
            for fd in (1, 2):
                os.dup2(null, fd)
            os.close(null)
            os.close(0)
            try:
                _isolate()
                result = json.dumps(fn(), allow_nan=False)
            except BaseException as exc:
                result = json.dumps(dict(error=type(exc).__name__ + ": " + str(exc)[:400]))
            buf = result.encode()
            while buf:
                buf = buf[os.write(3, buf):]
        finally:
            os._exit(0)
    os.close(wr)
    data = bytearray()
    try:
        deadline = time.monotonic() + timeout
        while True:
            left = deadline - time.monotonic()
            if left <= 0 or not select.select([rd], [], [], left)[0]:
                raise TimeoutError("controller preview timed out")
            part = os.read(rd, 8192)
            if not part:
                break
            data.extend(part)
            if len(data) > 131072:
                raise ValueError("oversized preview response")
    finally:
        os.close(rd)
        try:
            os.kill(pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        os.waitpid(pid, 0)
    if not data:
        raise RuntimeError("preview worker exited without a result")
    reply = json.loads(data)
    if isinstance(reply, dict):
        raise RuntimeError("preview: " + reply["error"])
    return reply


def _run(controller, frames, plan, window):
    segment = Feedback(plan, _SingleInput(controller), window=window)
    output = []
    for i, o in enumerate(frames):
        if segment.complete:
            break
        action, note = segment._propose(o)
        item = dict(input_step=o.step, reference=note["reference"], hold=note["hold"],
                    proposed=None, within_limits=None, stop_reason=None)
        output.append(item)
        if isinstance(action, Stop):
            item["stop_reason"] = str(action.reason)[:256]
            break
        if not isinstance(action, Action):
            raise TypeError("expected Action, Hold or Stop")
        arm, hand = map(np.asarray, (action.arm_target, action.hand_target))
        if any(v.shape != q.shape or v.dtype.kind not in "iuf" or not np.isfinite(v).all()
               for v, q in ((arm, o.arm.q), (hand, o.hand.q))):
            raise ValueError("expected finite arm and hand target vectors")
        u = np.concatenate((arm, hand)).astype(float)
        item.update(proposed=u.tolist(), within_limits=bool(
            np.all((u >= o.target_lower) & (u <= o.target_upper))))
        if i + 1 < len(frames):
            segment._confirm(o, frames[i+1], note)
    return output


def preview(ep, controller, rows, plan, window):
    if isinstance(controller, Feedback):
        raise TypeError("pass an update(o) controller, not a live segment")
    rows = (ep.control_observe(),) if rows is None else tuple(rows)
    status = ep._get("api/control/status?preview=1")
    if status["pending"] or status["fault"] or status["oldest"] is None:
        raise RuntimeError("preview requires a settled observation")
    if not 1 <= len(rows) <= status["history_page"]:
        raise ValueError("expected one to a page of observations")
    frames = tuple(getattr(r, "observation", r) for r in rows)
    dt = status["control_dt"]
    for i, o in enumerate(frames):
        if (o.session != status["session"] or not status["oldest"] <= o.step <= status["step"]
                or o.seq > status["seq"] or o.control_dt != dt
                or not np.isclose(o.sample_dt_s * o.samples_per_control, dt)
                or o.fingers != frames[0].fingers or o.map_fingers != frames[0].map_fingers):
            raise ValueError("expired or mismatched observation")
        if i:
            prev = frames[i-1]
            if (o.step != prev.step + 1 or o.seq <= prev.seq or
                    not np.isclose(o.sim_time - prev.sim_time, dt, atol=1e-5)):
                raise ValueError("expected consecutive observations in time order")
    def offline():
        ep._preview_only = True  # only in the worker's private copy
        return _run(controller, frames, plan, window)
    results = _worker(offline)
    out = []
    for item in results:
        for key in ("proposed", "reference"):
            if item[key] is not None:
                item[key] = frozen(np.asarray(item[key], dtype=float))
        ref, u = item["reference"], item["proposed"]
        out.append(Record(**item, reference_delta=None if ref is None or u is None else frozen(u-ref)))
    return tuple(out)
