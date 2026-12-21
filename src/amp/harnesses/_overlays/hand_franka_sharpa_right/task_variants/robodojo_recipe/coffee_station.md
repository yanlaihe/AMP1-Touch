# Coffee station

The scene contains a coffee machine with a spout and drip-tray grille, a front stack of
nested paper cups, and a rear stack.
Pick up only the top cup from the front stack of upside-down paper cups. Turn it upright and place it with its base on the drip-tray grille and its opening facing up directly under the coffee machine’s spout. Release it and leave the other cups nested.
The budget is 500 control steps.

The highest partial tier reached counts. Full success requires the final conditions.
Grasping is checked from pad contact, less than 3 mm of cup slip relative to the palm,
and cup motion with the hand.

| Score | Condition |
|---:|---|
| 25 | The target is grasped and fully withdrawn: its lowest point is more than 5 mm above the highest point of the next cup. |
| 50 | It is still grasped and withdrawn, its opening center is within 20 mm horizontally of the spout axis, and the lowest point of its base is above the grille. |
| 75 | It rests on the grille with its opening facing up (tilt below 15 degrees, base center within 10 mm vertically of the grille top, opening center within 20 mm horizontally of the spout axis), and every other front-stack cup has moved less than 10 mm from its start. |
| 100 | At episode end the 75 conditions hold, the hand has no contact with the cup, and measured hand openness is at least 0.8. The episode can finish early at this tier. |
