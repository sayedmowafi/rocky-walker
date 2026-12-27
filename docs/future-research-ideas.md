# Future research ideas

*Suggested by Amr Jallad ([@loliamro](https://github.com/loliamro)), December 2026.*

These are ideas for after v1. Nothing here is built, tested or planned, and none of it changes the current milestones. The first three can start in simulation, before the robot walks.

## 1. Walking with a missing leg

**Question:** if one leg fails, can Rocky keep walking on the other four?

- Hold one leg up in MuJoCo, then look for a new phase order and stance that keep the centre of mass inside the support polygon.
- The current rule of at least 3 feet down still allows one swinging leg, so a slow four-leg wave gait is a fair place to start.
- **Measure:** stability margin, speed and peak joint torque against the normal wave gait. The torque rule in the [design doc](design/2026-11-23-rocky-walker-design.md) is the pass or fail line.

## 2. Does direction matter when there is no front?

**Question:** is Rocky equally good at walking in every direction?

- Five legs repeat every 72°, so walking towards a leg and walking between two legs may not behave the same.
- Sweep the walking direction in simulation for the wave and star gaits.
- **Measure:** torque, stability margin and drift for each direction, drawn as a polar plot. If one direction is clearly better, the controller could turn slightly to use it.

## 3. Which gait costs the least energy?

**Question:** how much energy does each gait use per metre?

- Compare the wave and star gaits at several speeds, using the simulated joint torques and speeds.
- **Measure:** cost of transport, which is energy ÷ (weight × distance).
- On the real robot this needs a sensor that can carry the servo current. The INA219 in the [parts list](bom.md) is wired to sense battery voltage only.

## 4. How close is the simulation to the real robot?

**Question:** how much of what MuJoCo predicts survives on cheap MG996R servos?

- Send the same commands to the simulated leg and the bench leg, film the real one, and compare the joint angles.
- **Measure:** angle error, delay and dead band, with and without load.
- Add the measured delay and dead band back into the simulation and check whether the prediction improves. The results would help anyone building with the same servos.

## Want to try one?

Open an issue first, so that two people don't do the same work. A negative result is worth writing up in the build log too.
