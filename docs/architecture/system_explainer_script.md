# How the leaf-trimming robot works: a 3-minute explainer

Narration script for the architecture page `docs/architecture/proposed_a5/index.html` (diagram numbers below refer to it).
About 3 minutes spoken. *Italic lines are cues for the speaker.*

---

## 1. The hook (15 s)

> A tomato plant can't tell you it's sick. Its leaves can.
> When a leaf turns yellow or spotted, a grower walks the row with shears and cuts it off,
> plant after plant, hour after hour.
> Our robot does that walk for them. It finds the sick leaf, decides exactly where to cut, cuts it,
> checks that it fell, and moves on.
>
> To do that safely, it is built like a body. *(Diagram 1: point at the five layers, top to bottom)*

## 2. Five layers, one body (60 s)

**Eyes: the perception computer** *(pink boxes, layer 2)*
> A depth camera rides on the wrist. It sees colour **and** distance.
> An AI model spots diseased leaves and the point where each leaflet meets its stalk.
> A second step turns that flat picture into 3D: *where* to cut, and from *which direction*.
> This runs on a computer with an NVIDIA graphics card, because AI needs that horsepower.

**Brain: the main controller** *(violet and amber boxes, layer 3)*
> A Raspberry Pi runs the decision-maker, a *behaviour tree* (Diagram 3).
> Think of it as a checklist that never gets tired: row, area, height band, leaf.
> For every leaf it plans a path that touches nothing, using a 3D map the camera builds as it looks around (Diagram 7).

**Reflexes: the safety supervisor** *(red box)*
> Fifty times a second it asks one question: *is everything still safe?*
> Emergency button, cable link, motor faults, clock. Any doubt, and the robot stops (Diagram 8).
> Safety doesn't need the plan's permission. It always wins.

**Spinal cord: the motor controller** *(blue boxes, layer 4)*
> The brain thinks in joint angles. The motors need pulses.
> An ESP32 microcontroller translates, a thousand times a second.
> It smooths every motion and enforces speed limits. With no new command for 0.2 s, it stops on its own.

**Muscles and senses: the hardware** *(grey boxes, layer 5)*
> Stepper motors lift the arm and swing it; servos tilt the wrist and close the shear;
> one drive motor and car-like steering move the base along the row.
> Encoders and an IMU report back what *actually* happened, not what we *hoped* happened.

## 3. Follow one leaf (60 s)

*(Diagram 4, then Diagram 5: trace the arrows with a finger, top to bottom)*

> 1. The robot parks and **locks its wheels**. The base never moves while the arm works.
> 2. It scans a 5 cm height band. The camera spots a diseased leaf; the AI marks its base;
>    the estimator says: *"cut the stalk here, approaching from this angle."*
> 3. The arm moves to a **look pose** for a close-up check. Not sure? One more view from another angle.
> 4. The arm glides on a collision-free path to a point **30 mm in front of the cut**.
> 5. **Fine alignment**: the camera measures the stalk again and the arm corrects until it is within **1.2 mm**.
> 6. One straight **30 mm stroke** forward. The shear closes. The leaf drops.
> 7. The robot **checks** the leaf is gone, pulls back, and asks: *any more sick leaves at this height?*
> 8. Top band to bottom band, left side, then right side. Then the wheels unlock,
>    and the robot drives to the next area.
>
> Every command travels down the chart. Every measurement travels back up.
> That loop closes a hundred times a second.

## 4. Why it's built in layers (20 s)

> Each layer does **one job** and can be tested on its own.
> The vision can improve without touching the motors.
> The motors can be swapped without touching the plan.
> And if anything goes wrong at any level, the safety supervisor, the microcontroller's watchdog
> and the emergency stop button each stop the robot on their own.

## 5. Close (10 s)

> Eyes that measure in 3D. A brain that never skips a step. Reflexes that always win.
> Five layers working as one, so a grower can spend the day growing, not trimming.

---

### Speaker notes (if someone asks)
- **Why a behaviour tree?** It reads like a flowchart, and every failure has a planned answer: retry, skip the leaf, or stop safely.
- **Why a separate microcontroller?** Motor timing must never wait for a busy computer. The ESP32 keeps the motors smooth and safe even if the Pi hiccups.
- **Why lock the wheels?** A moving base would spoil millimetre-level cutting. The base parks, and the arm does all the work.
- **Why not watch the camera during the stroke?** In the last few centimetres the stalk slides to the edge of the image, so the robot aligns first and then cuts on the measured position (page section "Camera geometry").
- **How long per leaf?** Motors alone: under 4 s. With the camera checks: about 10 s, never more than 15 s; otherwise the leaf is skipped and retried once.
- **What is dashed in the charts?** The sprayer: pump and valves are a planned extension.
