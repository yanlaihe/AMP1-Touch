# Insert a Tube

## Capability dimension

Precision.

## Description

There is one tube and one rack. The goal is to insert the tube into the rack.

## Scoring

The episode receives the highest tier reached.

| Score | Condition |
| --- | --- |
| 25 | The hand holds the tube and the tube clears the table by more than 3 cm. |
| 50 | The hand holds the tube above an empty hole. The tube bottom is above the rack top and within 2 cm horizontally of the hole center. |
| 75 | The tube meets the rack's insertion depth, containment and upright checks. |
| 100 | After insertion the hand is open and all three checks hold at the end of the episode. |

The hand counts as open when its openness, computed from the measured joint angles, is at least 0.8.
Openness is 1 minus the largest finger closure. A finger's closure is the mean of `q_j / r_j`, each
term limited to the range 0 to 1, over that finger's joints with `r_j` not zero. The fingers are the
thumb (joints 0-4), index (5-8), middle (9-12), ring (13-16) and little finger (17-21), in the hand's
joint order. `r` in radians is
`[1.04, 0, 0.55, 0, 0.63, 0.9, 0, 0.7, 0.68, 1.05, 0, 1.2, 0.8, 1.05, 0, 1.2, 0.8, 0.1, 1.05, 0, 1.2, 0.8]`.
With every joint at 0 the openness is 1.
