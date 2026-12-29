# Assembly

[Back to the main page](../README.md)

The part letters A to H are the ones from the main page. **Each step picture
has its own letters**, explained right under it.

Work with everything unplugged unless a step says otherwise.

The wiring pictures show the Freenove ESP32-S3 starter kit. With another kit, match
the pin numbers, not the holes.

## Before you start: center every servo

Do this with nothing on the servo's shaft. A servo that isn't centered puts its
joint on crooked, and it can run out of travel on one side.

![Wiring one servo to center it](../photos/wiring-one-servo.png)

1. Upload [`servo_test`](../firmware/servo_test/servo_test.ino), then unplug USB.
2. Wire one servo as in the picture. Plug USB back in.
3. It swings back and forth three times, then stops at its middle. If it keeps
   spinning, it's a continuous servo and won't work here.
4. Unplug USB before you swap servos. From now on, don't turn the shaft. If you
   do, run the test again.

One small servo with nothing attached can run from the ESP32's 5V rail. Four
can't.

## How a servo goes into a printed part

| 1. Shaft first, cable outside | 2. Tabs rest on top |
|---|---|
| ![Servo above its opening](../photos/servo-in-1.png) | ![Servo seated](../photos/servo-in-2.png) |

Hold each servo with the two longer, pointed screws from its bag. Stop when
they're snug, because plastic threads strip easily.

## Step 1: base servo

![Base servo](../photos/step-1-base-servo.png)

- **A** Cable end of the servo, pointing away from the notch
- **B** Notch in the rim, where the cable leaves. This is the back of the arm

## Step 2: turntable

![Turntable](../photos/step-2-turntable.png)

- **C** Bearing ring, in the groove
- **D** Tall plate, on your right when the notch is farthest from you
- **E** Black lever, pointing left

Set the ring on the base and lower the turntable over it. It should turn freely
and not rock. Press the lever into its slot and onto the shaft, then add the
tiny center screw. **Do this before step 3**, because the shoulder servo covers
that screw.

## Step 3: shoulder servo

![Shoulder servo](../photos/step-3-shoulder-servo.png)

- **F** Servo, sliding in between the two ribs, shaft first
- **G** Cable end, **at the top**

## Step 4: upper arm

![Upper arm](../photos/step-4-upper-arm.png)

- **H** Shoulder shaft, poking out of the tall plate
- **I** Lever end, which goes over that shaft
- **J** Upper arm, level and pointing to the front

Screw the elbow servo into the upper arm first. Then hold the arm level, press
the lever onto the shaft and add the tiny screw.

## Step 5: forearm and claw

![Forearm and claw](../photos/step-5-forearm-and-claw.png)

- **K** Forearm, on the elbow shaft, about 20 degrees below straight
- **L** Claw servo, which goes in from the other side
- **M** Claw finger, half open

The same step, pulled apart:

![Forearm and claw, pulled apart](../photos/step-5-pulled-apart.png)

- **H** Upper arm, already on
- **K** Elbow shaft
- **L** Forearm. Its round end goes over K
- **M** Lever for the elbow
- **N** Claw servo. It goes into O, cable end to the front
- **O** The big opening in the forearm
- **P** Claw finger, over the shaft of N
- **Q** Lever for the claw
- **R** Fixed half of the claw. P closes down onto it

## Step 6: servo power

![The servo board](../photos/servo-board.jpg)

- **A** Side pins, to the ESP32
- **B** V+ screw
- **C** Servo channels 0 to 3. The black pins at the edge are ground
- **D** GND screw

1. Run two red jumpers from + on the USB-C adapter to V+, and two black ones
   from - to GND. Two of each, so they share the load.
2. **With no servo connected**, plug in the charger and measure between the two
   green screws. You want about 5 V, with V+ positive. If it reads 0 V, much
   more than 5 V, or a minus sign, stop and find out why.
3. Unplug the charger.

## Step 7: servo board to the ESP32

Connect GND, SCL, SDA and VCC as in the
[wiring table](../README.md#wiring). Plug in USB. With `starter_arm_pca9685`
loaded, the Serial Monitor should say "Servo board found." Now is also the time
to [put the board on your Wi-Fi](../README.md#software). Unplug USB again.

## Step 8: plug in the servos

Base on 0, shoulder on 1, elbow on 2, claw on 3. The brown wire goes on the
black pin. Lengthen the claw's cable with three male to female jumpers.

![Cable tie through the two windows](../photos/cable-tie-windows.png)

- **A** The two small windows in the back of the base
- **B** Cable tie
- **C** Shoulder, elbow and claw cables. Leave a loose loop above the tie, so
  the arm can turn
- **D** Base servo cable, through the notch

## Step 9: wake it up

1. Move each joint gently by hand and check that nothing scrapes.
2. Hold the upper arm level and the forearm slightly down.
3. Plug in USB, then the charger. Open the page and press **Wake up**. Let go
   as it moves and keep your fingers clear.
4. You should see the upper arm level, the forearm about 20 degrees below
   straight and the claw half open, as in the photo below.
5. Under **Control type**, pick **Joints** and move one part a little at a time.
   Keep a hand near **Stop**.
6. If the claw doesn't close all the way, or a joint sits a few degrees off,
   correct it under **Settings**. This build needed 15 degrees on the claw.
7. Move the servo board and the cables behind the base before you try big moves.

![The arm awake](../photos/arm-awake.jpg)

- **A** Upper arm, level
- **B** Forearm, about 20 degrees down
- **C** Claw, half open
- **D** Shoulder servo's cable
- **E** Servo board, **F** claw servo's cable, **G** servo power: move these out
  of the arm's reach

If a servo hums without moving or gets hot, unplug the charger.

To switch off: rest the arm on something, press Sleep, unplug the charger, then
USB.
