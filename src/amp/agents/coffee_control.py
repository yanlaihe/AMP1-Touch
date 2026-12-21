"""Opt-in reference text for the reviewable C1 interface. No task policy."""

REFERENCE = """
## In-kernel feedback control (C1)

You may write your own stateful Python controller in the current sandbox.
ep.control_observe(fields=...) returns an immutable snapshot without advancing time.
Fields default to ('joints','tactile_force'). For spatial data add 'tacmap' and
'depth', or 'map.thumb' etc for selected pads. For images add 'rgbd' or
'rgbd.cam_head' or 'rgbd.cam_right_wrist'. o.cameras maps names to rgb, depth
and calibration. o.map_fingers gives the spatial channel order. For an additional
read of the current frame pass expected_seq=o.seq. Old frames expire.

o.step is the number of control steps used. o.seq is the observation sequence.
o.sim_time is in seconds. o.remaining is the shared 500-step budget.
o.arm.q and o.hand.q are measured positions in radians (7 and 22 values).
o.arm.command and o.hand.command give the last sent targets, initially None.
o.tcp and o.tactile.pose are root-frame poses in metres and wxyz order.
o.joint_velocity and o.tcp_velocity are adjacent-frame differences (rad/s,
m/s and rad/s), initially None. Array values are read-only.

o.tactile.sample_steps has 0 entries at reset, then 10 samples oldest first at
4 ms intervals. o.fingers gives the five finger names in order. o.tactile.force
and force_tcp are [time,finger,xyz] resultant forces in N in the local pad and
TCP frames. contact_pos is local in metres. Check each <field>_valid mask.
in_contact and loaded are contact report and resultant above 0.01 N.
Spatial tacmap (uint8) and depth (float32 mm) are [finger,240,240] at step end.

ep.control_step(Action(arm_target,hand_target),expected_seq=o.seq) takes one
40 ms simulation step. Supply both absolute targets explicitly in robot joint
order. It returns observation, receipt, sent, terminal and reason.
ep.run_controller(controller,max_steps=N,fields=...) calls controller.update(o)
in the kernel until N confirmed steps, terminal, or Stop(reason). Return
Action or Stop. Do not submit motion recursively. The result includes steps,
callbacks, observation, remaining, reason, pending_id and terminal. The same
controller object may be reused in another cell if the kernel survived.
ep.stop_controller() revokes the lease. A dispatched action may still settle.
Never resubmit an uncertain command. Waiting and reading do not advance
simulation time. The wall deadline, execution limits and joint limits apply.
"""

FEEDBACK_REFERENCE = """
## In-kernel tactile feedback (C2)

For this experiment, write your own stateful tactile feedback controller. During contact, use current and past valid tactile samples to adjust ongoing commands online. Reading or logging signals, replaying fixed commands, or stopping alone does not demonstrate continuous adjustment. You choose the policy. In your report, distinguish observed feedback effects from assumptions.

segment = Feedback(plan, controller, window=8) accepts an explicit finite N by 29
reference array (1..500 rows, 7 arm then 22 hand targets in rad). Run a bounded
part with result = ep.run_feedback(segment, max_steps=N, fields=...).
Default fields are joints and tactile_force. Include tactile_force in custom fields.
The result has the same fields as run_controller. Use the same segment again
only at its last confirmed frame. segment.index is the next reference row,
segment.complete means all rows were consumed. No automatic continuation.

Implement controller.update(o, ref, current, past). o is the current C1 observation.
o.target_lower and o.target_upper are the current 29 joint command bounds in rad.
Collision and other execution checks still apply. ref is an Action with arm_target
and hand_target. Return Action(arm_target, hand_target) for the next control step,
Hold(Action(...)) to spend one step without consuming the reference row, or
Stop(reason) to end this call without sending a command. No automatic clipping.
On rejection or an uncertain result, inspect status and do not replay the segment.

current is the current tactile window. past is a tuple of up to window (1..16)
prior windows in this segment, oldest first. Each has step, seq, sample_steps,
force_tcp [time,5,3] in N, valid [time,5], count [5], mean [5,3] (valid vector
mean) and peak [5] (maximum valid vector norm). Empty fingers have count zero
and NaN mean and peak. Reset has zero samples. Arrays are read-only.
"""


CV1_INTRO = '**Tactile sensing and feedback**\n\nYour hand is equipped with five fingertip tactile sensors. Tactile feedback can complement vision by providing local information about physical contact and interaction that may be difficult to observe visually.\n\nConsider using tactile sensing when establishing, maintaining, or changing contact with objects. You can inspect current and historical tactile data and write your own Python controllers to respond to sensor feedback during motion.\n\nFeedback controllers run at 25 Hz in simulation and have access to tactile force samples collected at 250 Hz. They can maintain internal state and adjust commands at each control step without additional model calls.\n\nYou decide when and how to use vision, tactile sensing, proprioception, and feedback control according to the task and your observations.'
CV1_VISION = 'Use visual observations, tactile sensing, and proprioception to verify the state of the robot and its physical interaction with the environment. Tactile sensing can provide contact information that is difficult to infer from images alone. Look at the cameras before acting and after each motion.'
CV1_SDK = """
## Optional feedback interface
Feedback(plan, controller, window=8, inherit=None, joints=False) accepts a finite
array of absolute joint targets in radians (rows in time, arm then hand), or
plan=None for a policy without a reference. ep.run_feedback(segment, max_steps=N,
fields=...) uses the same fields and return format as ep.run_controller.
Select fields explicitly, e.g. ('joints',) for proprioception alone.
controller.update(o, ref, current, past) receives the current observation,
an Action reference or None, the current sensor window and up to 1..16 older
windows (oldest first). Return Action, Hold(Action(...)) to spend a step without
consuming a reference row, or Stop(reason) to stop without motion. Check
o.target_lower and o.target_upper in radians. Limits are enforced without clipping.
segment.index counts consumed rows or unheld actions. segment.complete indicates
an exhausted plan. Execution stops at the call bound or episode end.

Each window includes step, seq, sim_time, fingers and sample_steps. With
tactile_force it includes force_tcp, valid, count, mean (valid vector mean in N),
peak (maximum valid norm in N), force, contact_pos, in_contact, loaded and their
validity masks. Missing samples are not zeros. Empty means and peaks are NaN.
A resultant may cancel. The loaded threshold is a sensor classification only.
Spatial fields depth and tacmap are opt-in, in map_fingers order. RGBD is live
only. joints=True stores arm and hand observations and sent commands as well.
Check field availability if the selection changes. To reuse history at the same
confirmed step, pass inherit=previous_segment. segment.clear_history() forgets
its observation windows. After intervening motion start a new segment. After
errors check status and state; never replay an uncertain action. Controller
variables belong to the kernel and are not rolled back or restored on restart.
"""


def cv1_prompt(text):
    """Compose the touch variant only, retaining all original visual checks."""
    import re
    text = re.sub(r"\*\*Images are how you verify everything\.\*\* Look at the cameras before acting, and after every\s+motion\.", CV1_VISION, text)
    text = re.sub(r'`observe\(\)\["held"\]` names an object when.*?motion checks\.', '', text, flags=re.S)
    text = re.sub(r'`observe\(\)\["held"\]` reports a grip judged from the fingertips; ', '', text)
    text = re.sub(r'`ep.observe\(\)\["held"\]` is None or contains.*?\.', '', text, flags=re.S)
    text = text.replace('The server reports its estimate of what is held in `observe()["held"]`.', '')
    text = text.replace("`held` (None or {`object`, `reason`})", "`held` (always None, no automatic grip estimate)")
    text = text.replace("`held=None` what is held now", "`held=None` default collision check, no grip estimate")
    return text.replace('(C1)', '').rstrip() + "\n\n" + CV1_INTRO + "\n" + CV1_SDK


SENSING = """Look at the cameras before acting and after each motion. Before planning,
consider what vision, fingertip sensing and joint measurements can each tell
you about this task, and what each could miss."""

# Keep these questions next to the decisions, outside the shared vision prompt.
CONTACT_PLAN = """   **Plan for contact.** Which task conditions are met, unmet or uncertain?
   Separate measurements from estimates. Consider inspecting the available
   signals. What changes across fingertips, images and measured motion would
   support or contradict your estimate, especially during a change in
   support or a controller handoff? If the effect of a command is uncertain,
   could you safely test a small, reversible change to one variable? Predict
   the response and decide when to stop. If useful, let the result inform
   how you adjust commands within bounds between images. You choose the method.
"""

CONTACT_CHECK = """   At each transition, compare your prediction with observations. Did feedback
   change the command, did motion follow, and did the task state improve?
   Check for drift or oscillation and whether the effect lasted. Update your
   estimate if needed. Weigh the likely benefit of another test or adjustment
   against the risk to progress and the steps needed to finish.
"""

TACTILE_INDEX = """**Fingertip observations**

Only the five fingertips sense touch. Any colliding surface, including another
finger, can contribute. A falling load alone cannot distinguish lost contact
from a transfer of support. Other parts of the hand can touch without a pad
signal. Check timing and validity. A contact point, a load
and an indentation are different observations. A blank map can coexist with
force. A force sample covers a physics interval. Depth and TacMap describe
geometry at the control endpoint, after motion during that interval. At reset
the force window is empty.

Optional inspection in the notebook, without advancing the simulation:
```python
rows = ep.sensor_page(count=3, fields=("tactile_force", "tacmap"))
r = rows[-1]
print(r.step, r.fingers, r.count, r.mean, r.peak)
show(w01.maps(rows))
```
Rows are oldest first. r.observation has the live layout without cameras.
Match by step. t_rel_s gives sample times relative to step end. Compare vectors in a common frame. Inside
update(o), o.tactile is current and o.history contains prior windows with
flat fields such as mean. At 25 Hz the controller can respond to 250 Hz force
samples without another model call.

To test your own update(o) before moving, try ep.preview_controller(controller,
rows, plan=None) on already observed inputs. It runs a separate copy for up
to 3 seconds with no live requests or file access. Preload dependencies. Inspect proposed targets,
within_limits and stop_reason. Recorded inputs and bounds stay fixed. This
does not check collisions or predict physical outcomes. Keep all motion checks.
After ep.run_controller, result.history pairs input_step with the confirmed
step, reference, sent, measured and tracking_error (measured minus sent).
Compare with observations at those steps. See help(ep.preview_controller).
"""

CONTROLLER_INDEX = """
For local control use ep.run_controller(controller, max_steps=N, plan=None,
window=8, fields=...). In update(o), o.reference is an Action from an optional
plan (rows of absolute arm then hand targets in radians) or None. o.history
contains up to window prior sensor windows from this call, oldest first
(window 1..16). Hold(Action(...)) uses a step without consuming the reference.
Check o.target_lower and o.target_upper in radians. Limits are enforced without
clipping. For a cursor and history across calls see help(Feedback) and
help(ep.run_feedback).

With tactile_force, o.tactile, history windows and ep.sensor_page rows share
force_tcp, force_tcp_valid, valid, count, mean and peak. valid also requires
finite samples. mean is a valid vector mean in N and peak the largest valid
norm in N. Both are NaN for fingers without valid samples. Vector cancellation
is possible. Use help(ep.sensor_page) for recorded frames and help(w01) for
hand geometry, w01.contact_window, processing and plots. Check selected fields
and masks. Match result.history input_step (decision) and step (outcome)
to ep.sensor_page(first=..., count=...) in pages of up to 16. last_chunk in
ep.observe() describes ordinary trajectories only. Each run_controller call
starts fresh history and plan position for update(o). Reusing the Python
object preserves its variables, even after an error, until kernel restart.
On a control loop exception inspect ep.last_control_error before another loop for
confirmed history, last confirmed observation, phase, action_id and outcome.
ep.status() describes the episode only. Reobserve with ep.control_observe()
before replanning. Never replay an unknown action or resume a failed segment.
"""


def cv11_prompt(text):
    """Only the sandboxed W01 condition receives contact planning guidance."""
    current = cv1_prompt(text).removesuffix(CV1_SDK)
    for anchor, replacement in (
        (CV1_VISION, SENSING),
        ("2. **Act**", CONTACT_PLAN + "2. **Act**"),
        ("4. **Recover**", CONTACT_CHECK + "4. **Recover**"),
        (CV1_INTRO, TACTILE_INDEX),
    ):
        if current.count(anchor) != 1:
            raise ValueError(f"missing or ambiguous W01 prompt anchor: {anchor[:24]}")
        current = current.replace(anchor, replacement)
    current = current.replace("for the complete last action. An integer chunk ID selects",
                              "for the last settled motion (one trajectory or one controller call with confirmed steps, chunk_id=None for control). An integer trajectory ID selects")
    return current + CONTROLLER_INDEX


def newton_reference(text, horizon):
    """Replace legacy scene facts only in the Newton W01 harness."""
    def section(start, end, replacement):
        nonlocal text
        if text.count(start) != 1 or text.count(end) != 1:
            raise ValueError("Unexpected W01 harness layout")
        i = text.index(start)
        text = text[:i] + replacement + text[text.index(end, i):]

    section("**The instruction carries a task recipe.", "## Sharpa W01 hand control", "")
    section("The initial hand posture is slightly", "The Panda base is at root", """Read the initial hand angles from hand_state().

### Cameras and root frame

The Newton world frame coincides with the robot root. +Z points up.
`cam_head` is fixed. `cam_right_wrist` moves with panda_link8.
RGB and depth may differ in resolution. Use the corresponding calibration
from ep.camera(name, depth=False) or ep.camera(name, depth=True).
""")
    text = text.replace("The task recipe gives the score conditions for this episode.", "The instruction gives the task goal.")
    text = text.replace("the shared 500-step budget", f"the shared {horizon}-step budget")
    text = text.replace("including the table and other fingers", "including the table when present")
    text = text.replace("Any colliding surface, including another\nfinger, can contribute.",
                        "Robot self-collisions are disabled. External surfaces can contribute.")
    return text + """
Newton SensorTactile supplies pad deformation. With spatial control observations,
taxel_status is 255 outside the pad, 0 for clear and 1 for a hit. Other values
indicate unresolved readings. Check map validity separately from force validity.
"""
