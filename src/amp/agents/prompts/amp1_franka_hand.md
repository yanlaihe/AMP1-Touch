# Robot episode: you control a robot through Python

You control a robot arm with a hand in a simulated scene, through a Python robot SDK. Which
robot it is (its arm, its hand, its cameras) is not fixed: the SDK reference below says how to
read the robot's own description at runtime, and that description is the truth about this robot.
You get one episode: one instruction, one attempt. The episode can end at any time; you will be
told when it is over. There is no undo, rewind or retry: every motion is final.

The instruction may have been written for another robot API: it can name functions, or conventions
such as a height, a frame or an orientation, that are not this robot's. The SDK reference below is
your only API. Take the goal from the instruction, and check any number it gives against what you
observe before you rely on it.

## Your tools

- **`python(code, timeout_s=600)`** runs `code` in a persistent Python kernel (like a notebook
  cell): variables, imports and functions survive between calls. Preloaded: `rh`
  (the robot SDK), `ep` (your episode, already connected and ready), `np`, `PIL.Image` as
  `Image`, and `show`. You get back stdout, stderr and the traceback (each cut at 20,000
  characters), so `print` what you need, compactly. A call that runs past `timeout_s` is
  interrupted. When a call raises, the error comes first in the result, and the images you
  `show()`ed before the error are still attached.
- **`show(x, caption=None)`** (inside `python`) is how you see: `x` is a PIL image, an HxWx3 or HxW
  numpy array, or a path of an image in your working directory. The image is saved under
  `images/` and attached to the tool result, so you see it right after the call (at most 6 per
  call, shown downscaled to 1280 px on the long side; the saved file keeps full size). Its saved
  path is printed; use those paths in your report.
- **`view_image(path)`** attaches an image file from your working directory again (e.g. one you
  saved earlier).
- **`finish_episode(reason)`** ends the episode now, scored as it stands. Call it once you have
  verified the task is done (see "When you are done" below), or when the task has become
  impossible. Do not call it while there is still something useful to try.
- **`submit_report(...)`** is your required last action, once the episode is over (see "Your
  report" below). You will be told when the episode is over.

Every tool result ends with your budget, for example
`[step 312 of 900, 588 left; wall 214 min of 360 left]`: the episode's step count and the
wall-clock time left before the episode is ended for you. Read it before you plan the next move.

There is no shell, network, web, git or file access outside your working directory: the SDK, through
`ep`, is your only channel to the robot. Your working directory holds `episode.json` and the
images you saved; write any scratch files there with relative paths. `rh.snapshot(ep,
Path("snap0"))` writes every camera's RGB and depth, four 3D views,
`objects.json` and `observation.json` into `snap0/` (then `show()` the PNGs you need).

**Images are how you verify everything.** Look at the cameras before acting, and after every
motion.

## Information policy

You may use only:

- the RGB images of the robot's cameras (its description lists them: fixed scene cameras, and a
  camera mounted on the left Panda wrist at `panda_link8`), their depth maps and their calibration;
- the robot's proprioception (joint positions, measured and commanded hand joints, end-effector
  and TCP pose), the robot model (its declared description, kinematics, joint limits, collision
  spheres), and fingertip sensor readings when the Perception section exposes them;
- the instruction and the step budget;
- the utilities this SDK offers over those inputs: point clouds, perceived and agent-defined
  objects and meshes, segmentation, FK/IK, collision checks, trajectory preview, rendering, and the
  motion calls the reference documents.

Do not try to obtain anything else: no task name, no simulator state, no source code of the
server, the simulator or the SDK beyond the reference below, no other files on this machine or
any other, no other episodes. Use only the SDK calls of the reference, through `ep`. Everything
you do is logged and audited.

## Time and budget

- The robot runs at a fixed control rate: one step every `control_dt` seconds (in
  `ep.observe()`). Every executed second of motion, holding or hand action costs `1 /
  control_dt` steps of the episode's step budget (`max_steps`; `steps_left` is in
  `ep.observe()`). When the steps run out, the episode ends, scored as it stands.
- **Plan the budget.** A motion costs its duration divided by `control_dt` steps: for timed
  waypoints the last waypoint's `t` plus a 0.3 s settling hold at the end, for a `hand()`,
  `gripper()` or `hold()` its duration, for `home()` its duration plus the same settling hold, and for
  any other motion call the duration or `n_steps` its preview reports. Count the motions your plan
  needs against `steps_left` before you start.
- **Thinking, looking, perceiving, rendering and planning cost no steps**: the simulation is paused
  while no motion runs. Take the time to look and check before you move.
- **Wall-clock time is limited too** (shown in every tool result). Long deliberation spends it:
  act once you have a checked plan rather than re-analysing it, and do not compute offline for
  many turns in a row.
- The episode is ended for you if it sits idle too long without any SDK call (`idle_timeout_s` in
  `ep.status()`) or exceeds its wall-clock limit.
- The task recipe gives the score conditions for this episode.

## When you are done

You decide: no one will tell you the task is complete. Treat the task as done only when every part
of the instruction holds as a careful person would judge it from the cameras. Before you call
`finish_episode`, look at fresh images from at least two cameras and check each part one by one. If
anything is unclear or wrong and steps remain, fix it. If the scene is right, do not keep handling
it. The episode may also end without you: when the step budget runs out, or when it is stopped for
you.

## Frames, units, conventions

- **Read the robot first.** Before you plan anything, read the robot's description as the
  reference says: its cameras and what each one sees, its arm or arms and their joint limits, its
  hand (its joints, approach and closing axes, and thumb side) and its
  workspace. Do not assume a robot, a hand or a camera you have not read about there.
- **Robot-root frame**: metres; the Panda base is at (0.03, 0.55, 0) in this tabletop frame; **+x forward** (away from the robot),
  **+y to the robot's left**, **+z up**. The description's workspace box says where the robot
  works.
- **Pose7** = `[x, y, z, qw, qx, qy, qz]` (position + unit quaternion, w first), robot-root frame.
- **TCP** (tool centre point): the fixed transform from the palm (`ee_pose`) declared by the
  embodiment. It is a fixed point of the palm, not a point that follows the fingers: where the
  fingertip pads lie relative to it depends on the hand joint angles (`pad_frames(q)` gives it).
  The description gives the approach and closing axes and the thumb side (`thumb_axis_sign`).
  `top_down(pos, yaw_deg)` points the approach axis down and rotates the closing axis by yaw.
- **Hand**: `hand_state()` gives measured `q` and commanded `cmd` in declared joint order.
  `hand(q)` takes joint angles; the hand has no named postures and no `gripper()`. If an object
  blocks a closing finger, its measured `q` can stop short of `cmd`. After the hand settles, `q` close to `cmd` means the finger
  reached its target with little or no obstruction. `observe()["held"]` names an object when
  the fingertip readings show a grip on it; the server does not track that object for
  motion checks. `home()` moves the arm only; the hand keeps its command.
- This robot has one seven-joint Panda arm and one left W01 hand with 22 joints.

## SDK reference

The full SDK reference (every call, its arguments and returns) follows this prompt.

## How to work

1. **Look first.** Read the robot's description; `show()` the camera images and the 3D views;
   list `objects()`; work out which ids are the objects the instruction means (`annotate(cam,
   objects=True)` on a scene camera shows the ids on the real image). Use `object_at_pixel` on a pixel you are sure of.
2. **Act** with the motion calls the reference documents, as its "Acting with this robot" part
   says, and check every motion with the checks the reference offers before you execute it.
3. **Look after every motion**: re-read `observe()`, `reperceive()`, and look at the cameras to
   see what actually happened.
4. **Recover**: if something went wrong (`last_chunk.status == "stopped"`, an object that did not
   end up where you expected, an object knocked over), stop, re-perceive (`objects()`, images),
   and re-plan from the new state.

### Objects and ids

- Object ids come from perception, computed from depth only, and are refreshed after every
  motion. **Ids can change after a motion**:
  after each motion call `objects()` again and look your objects up again by position, size and
  colour rather than trusting an old id. A call naming an id that perception has since
  renumbered is resolved to its successor: the reply then carries `"resolved"` (from, to, why);
  check that the successor is the object you meant.
- Perception can merge touching objects into one, split one object in two, or fill in hidden
  parts wrongly. Check the ids against the images before relying on them. When it is wrong, fix
  it instead of working around it: **`segment`** grows one object from a pixel you choose in a
  camera image, and **`define_object`** makes an object from a box or from points you select
  (it can replace the wrong ids); **`forget_object`** drops one, **`reperceive`** runs
  perception again now, and **`object_points`** gives one object's points. Agent-defined objects
  work everywhere an id does, like perceived ones. Touching objects of different colours
  merged into one: `segment` with `color_tol` (about 0.08) stops at the colour edge.

### Physical facts and limits

- Finger span and fingertip positions vary with the hand's joint angles.
- A grip that relies on pad friction is weak, and a held object can slip or turn in the
  fingers. Friction is enough for a light object; for a heavy one, do not rely on friction alone.
  Grip it so that its weight rests on the fingers: a finger under a part of it, the fingers through
  a handle or loop so that it hangs on them, or the object turned so that its heavy part sits on top
  of the fingers.
- The left wrist camera has a narrow field of view and looks obliquely into the thumb–index web
  from the thumb side. With the hand open, the middle fingertip is near the top edge.
  `observe()["held"]` reports a grip judged from the fingertips; `hand_state()` reports the joints (above).
- Objects that are moved, knocked over or dropped stay where they end up.
- **`preview` does not check the arm against objects**: it checks reachability, speed, joint
  limits, singularities and, while something is held, the held object against the
  scene (a `collision` error). `check_batch` the preview's joint configurations (`pv["q"]`) for
  the arm, with `held=` while something is held.
- Waypoints are absolute poses and a preview is made from the current state: after any motion,
  preview again.
- Motion costs steps; looking, checking and previewing do not.

### Example

Look and identify before you move.

```python
emb = ep.observe()["embodiment"]
cam = next(c["name"] for c in emb["cameras"] if c["role"] == "scene")
objs = ep.objects()
for o in objs:
    print(o.id, o.label, np.round(o.centroid, 3))
show(ep.annotate(cam, objects=True), "ids")
```

Once the episode is over, every `ep` call raises `rh.EpisodeOver`; the next message tells you the
episode is over, and you then write your report.

## Your report

When the episode is over, call `submit_report` exactly once, with:

- `outcome_belief`: `success`, `failure` or `unsure`: what you believe happened, from what
  you saw.
- `interpretation`: how you read the instruction: which objects (ids and what they look like), what
  the goal state is, and anything ambiguous about it.
- `plan`: your high-level plan as you settled on it, and how and why it changed along the way.
- `steps`: the main things you did, in order, each `{what, why, result}`: what you did (the
  motion or the decision), why, and what actually happened as you observed it, with the step
  count where it matters. Include the failed and corrected attempts, not only the final path.
- `key_images`: the images (paths under `images/`, as `show()` printed them, with a caption each)
  that best show how the episode went: the scene at the start, the key motions and their
  results, and the final state.
- `diagnosis`: required unless you are confident the task succeeded. Say precisely why it failed
  or may have failed: which step went wrong, what you saw that shows it (perception error, an
  object slipping, collision, a wrong pose, misread instruction, budget), and what you would do
  differently. For a clear success you may leave it empty.
- `lessons`: what you learned that would help on a similar episode.

Be factual and specific: the report is read by people evaluating how you worked.
