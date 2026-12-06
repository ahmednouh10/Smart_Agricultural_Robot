# How the leaf-trimming robot works: a 3-minute explainer

Narration script for the deployment architecture chart (`robot_architecture_deployment.png`).
About 3 minutes spoken. *Italic lines are cues for the speaker.*

---

## 1. The hook (15 s)

> A tomato plant can't tell you it's sick. Its leaves can.
> When a lower leaf turns yellow or spotted, a grower walks the row with shears and cuts it off,
> plant after plant, hour after hour.
> Our robot does that walk for them. It finds the sick leaf, decides exactly where to cut, cuts it,
> checks that it fell, and moves on.
>
> To do that safely, it is built like a body. *(point at the five layers, top to bottom)*

## 2. Five layers, one body (60 s)

**Eyes: the perception computer** *(pink layer)*
> A small depth camera rides on the wrist. It sees colour **and** distance.
> An AI model, trained on our own greenhouse photos, spots diseased leaves and the point where each leaf meets its stem.
> A second step turns that 2D picture into 3D: *where* to cut, and from *which direction*.

**Brain: the main controller** *(green layer)*
> A Raspberry Pi runs the decision-maker, a *behaviour tree*.
> Think of it as a checklist that never gets tired: row, area, height band, leaf.
> For every leaf it plans a collision-free path, lines up the shear in front of the stem,
> makes one straight cutting stroke, and pulls back.

**Reflexes: the safety supervisor** *(red ellipse)*
> Fifty times a second it asks one question: *is everything still safe?*
> Emergency button, cable link, motor faults, clock. Any doubt, and the robot stops.
> Safety doesn't need the plan's permission. It always wins.

**Spinal cord: the motor controller** *(blue layer)*
> The brain thinks in joint angles. The motors need pulses.
> An ESP32 microcontroller translates, a thousand times a second.
> It smooths every motion, enforces speed limits, and, with no new command for 0.2 s, it stops on its own.

**Muscles and senses: the hardware** *(grey layer)*
> Stepper motors lift the arm and swing it; servos tilt the wrist and close the shear;
> one drive motor and car-like steering move the base along the row.
> Encoders and an IMU report back what *actually* happened, not what we *hoped* happened.

## 3. Follow one leaf (60 s)

*(trace the arrows with a finger, top to bottom)*

> 1. The camera spots a spotted leaf. The AI marks its base. The estimator says:
>    *"cut here, 3 cm in front of the stem, approaching from this angle."*
> 2. The mission manager **locks the wheels**. The base never moves while the arm works.
> 3. The arm planner finds a path that touches nothing, and the arm glides to a point just in front of the stem.
> 4. **Fine alignment**: the camera looks again and the arm corrects its last fraction of a millimetre.
> 5. One straight **30 mm stroke** forward. The shear closes. The leaf drops.
> 6. The robot **verifies** the leaf is gone, retracts, and asks: *any more leaves at this height?*
> 7. Top band to bottom band, left side, then right side. Then the lock releases,
>    and the robot drives to the next area, measuring every centimetre.
>
> Every command travels down the chart. Every measurement travels back up.
> That loop closes a hundred times a second.

## 4. Why it's built in layers (20 s)

> Each layer does **one job** and can be tested on its own.
> The vision can improve without touching the motors.
> The motors can be swapped without touching the plan.
> And if anything goes wrong at any level, the safety layer and the microcontroller's watchdog
> each stop the robot on their own.

## 5. Close (10 s)

> Eyes that measure in 3D. A brain that never skips a step. Reflexes that always win.
> Five layers working as one, so a grower can spend their day growing, not trimming.

---

### Speaker notes (if someone asks)
- **Why a behaviour tree?** It is readable as a flowchart, and every failure has a planned answer (retry, skip the leaf, or stop safely).
- **Why a separate microcontroller?** Motor timing must never wait for a busy computer. The ESP32 keeps the motors smooth and safe even if the Pi hiccups.
- **Why lock the wheels?** A moving base would spoil millimetre-level cutting. The base parks, and the arm does all the work.
- **What is dashed in the chart?** The sprayer: pump and valves are a planned extension.
