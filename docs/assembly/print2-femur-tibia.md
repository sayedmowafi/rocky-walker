# Print 2: femur + tibia

This finishes the bench leg. It builds on [print 1](print1-hip.md): the hip bracket on the bench
mount, with servo 1 (hip yaw) and servo 2 (hip lift) already in place.

## What you need

![Parts for print 2](media/p2-01-kit.png)

| Item | Qty | Notes |
|---|---|---|
| Femur fork (printed) | 1 | Two arms and a bridge |
| Femur cradle (printed) | 1 | Holds the knee servo |
| Tibia (printed) | 1 | Round spike with a ball foot |
| MG996R servo | 1 | **Servo 3, the knee.** A good Reland Sun |
| Aluminium disc horn | 2 | One for servo 2 (hip lift), one for servo 3 (knee) |
| 623 bearing | 2 | One in the femur fork, one in the tibia |
| M4 × 12 | 4 | Knee servo ears, threaded straight into the plastic |
| M3 × 12 | 3 | Femur fork to femur cradle, threaded straight into the plastic |
| M3 × 6 | 8 | Printed arms into the horns, 4 per horn. Nothing longer: it would hit the servo |
| M3 × 8 | 2 | The two pivots (femur, knee) |
| M3 washer | 4 | Two under each pivot bearing |

## Before you start: centre the servos

A servo is "centred" at 1500 µs, the middle of its travel. Bolt every arm on at that position, so
each joint can swing equally both ways.

1. Plug **servo 2** (hip lift, already in the hip bracket) into the ESP32 tester and send `c`.
   While it holds, press a horn onto its spline and tighten the horn's centre screw. Send `o`.
2. Do the same with **servo 3** (knee) before it goes in the cradle.

**Where each joint sits at centre** (1500 µs):
- hip yaw: the leg points straight out;
- hip lift: the femur is level;
- knee: the tibia hangs about 80° below the femur.

Fit each horn so the joint is in this pose while its servo holds centre.

| Side | Top | Overview |
|---|---|---|
| ![Centre pose, side](media/centre-side.png) | ![Centre pose, top](media/centre-top.png) | ![Centre pose](media/centre-iso.png) |

## Step 1: Knee servo into the femur cradle

![Knee servo into the cradle](media/p2-02-knee-servo.png)

- Servo 3 goes in **base first, spline facing out** of the open side.
- Its cable goes out through the slot in the end wall. The first 8 mm of cable is stiff, and the
  slot takes that part straight.
- 4× M4 × 12 through the ears. Drive them in slowly: they cut their own thread.

## Step 2: Join the fork to the cradle

![Fork onto the cradle](media/p2-03-fork.png)

1. **623 bearing** into the fork arm with **one big hole** (not the arm with four small holes).
   Press it in from the inside face until it sits flat on the lip.
2. Put the fork's **bridge** flat against the cradle's **back face**: the end away from the knee
   servo's spline.
3. 3× M3 × 12 from inside the fork, through the bridge into the cradle. They cut their own
   thread, so drive them slowly and stop when snug.

## Step 3: Femur onto the hip

![Femur onto the hip](media/p2-04-femur-on-hip.png)

1. Put 2 washers on an M3 × 8 and keep it handy.
2. Slide the femur over **servo 2**:
   - the arm with **four holes** goes on servo 2's horn;
   - the arm with the bearing goes on the other side, against the hip bracket's cradle floor.
3. Hold the femur **level** (straight out from the hip), then fit 4× M3 × 6 through the arm into
   the horn.
4. From outside, push the M3 × 8 through the bearing, with the 2 washers between the bearing and
   the cradle floor. Thread it into the floor until it's snug, then stop.
5. Lift the femur gently by hand. It should swing smoothly with nothing rubbing.

## Step 4: Tibia onto the knee

![Tibia onto the knee](media/p2-05-tibia.png)

1. **623 bearing** into the tibia's arm with one big hole, from the inside.
2. Slide the tibia over the **knee servo**: the four-hole arm goes on the horn, and the bearing
   arm goes on the cradle-floor side.
3. With servo 3 centred, set the tibia to hang about **80° below the femur**. That's the middle
   of the knee's −135° to −20° range. Then fit 4× M3 × 6 into the horn.
4. M3 × 8 with 2 washers through the bearing into the femur cradle's floor, until snug.

## Done

![Finished leg on the bench mount](media/p2-06-done.png)

**Before powering:**
- Clamp the bench mount's tail to the desk, with its front end on the edge, so the whole leg
  hangs over.
- Leave a loose loop in each servo cable at every joint, so the full swing doesn't pull on them.

**Test one servo at a time**, same as the hip:
1. `c` centres it.
2. Small moves: `1400` / `1600`.
3. Then `1300` / `1700`.
4. Stop and tell me if anything rubs, buzzes while standing still, or a joint hits something.

The TPU foot cap comes later; the bare ball foot is fine for bench tests.
