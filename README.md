# MG90S Robot Arm: a 3D-printable four-servo desk arm

> ### Work in progress
>
> Printed, assembled, and **moving from the phone page**. It hasn't been
> measured yet, so there are no lift, accuracy or endurance results. See
> [Status](#status) before you build one.

A small desk arm that turns, lifts, bends and grips. It runs on four MG90S
hobby servos and an ESP32-S3, prints in about **88 g of PLA** without supports,
and you drive it from a web page on your phone. No app, no extra Arduino
libraries.

<a href="https://x.com/hectorangulo_/status/2137747168379408481"><img src="photos/arm-moving.webp" width="360" alt="The arm copies a small 3D arm on a phone as a thumb drags it"></a>

*Drag the 3D arm on the phone, and the real one follows. December 28, 2026.*

**Videos and progress:** [@hectorangulo_ on X](https://x.com/hectorangulo_)

> **You don't need the Freenove kit.** Some pictures here show the Freenove
> ESP32-S3 starter kit, because that makes them easier to follow. An ESP32 and a
> breadboard are enough, and other starter kits should look very similar. The pins may sit in different
> places on your board or extension board, so go by the pin **number**, not the
> hole. If your board doesn't have pins 41 and 42, pick two free ones and change
> `SDA_PIN` and `SCL_PIN` at the top of
> [the code](firmware/starter_arm_pca9685/starter_arm_pca9685.ino).
> `servo_test` uses pin 1, set by `SERVO_PIN`.

![MG90S Robot Arm, exploded](photos/arm-exploded.png)

| | Part | | Part |
|---|---|---|---|
| **A** | Base | **E** | Claw finger |
| **B** | Turntable | **F** | MG90S servo, 4 of them |
| **C** | Upper arm | **G** | Black plastic lever from the servo bag, 4 of them |
| **D** | Forearm, with the fixed half of the claw | **H** | Bearing ring |

The text on this page uses these letters. A picture with its own letters says so
under it.

| | |
|---|---|
| **Cost** | About $68 in parts, if you have a 3D printer ([parts list](#bill-of-materials)) |
| **Joints** | 4: base turn, shoulder, elbow, claw |
| **Joint limits in the code** | Base 80 degrees each way, shoulder -30 to 75, elbow -100 to 60, claw 2 to 50 |
| **Joint speed** | 90 degrees per second at most (set in the code) |
| **Servos** | 4 × MG90S, 180 degrees, 1.8 kg·cm at 4.8 V, 13.5 g each (used here: Miuzei) |
| **Reach** | 142 mm from the shoulder to the middle of the grip (design) |
| **Shoulder height** | 81 mm above the desk (design) |
| **Base** | 128 mm across |
| **Load** | Keep it under about 20 g (estimate, not tested) |
| **Controller** | ESP32 (used here: Freenove ESP32-S3 WROOM) and a PCA9685 servo board |
| **Servo power** | 5 V, 3 A, separate from the ESP32. One servo draws about 120 to 250 mA moving and 700 mA stuck ([source](https://protosupplies.com/product/servo-motor-micro-mg90s/)) |
| **Control** | Web page on your own Wi-Fi: 3D view, thumb pads, drag the hand, saved poses |
| **Printed parts** | 6, in PLA, about 88 g (estimate) |
| **Version** | v0.1 (2026-12-29) |
| **License** | [CC BY-SA 4.0](LICENSE) |

![The arm awake, holding its starting pose](photos/arm-awake.jpg)

*The real arm on December 28, 2026, just after Wake up. In this picture only: A
upper arm, level. B forearm, about 20 degrees down. C claw, half open. D shoulder
servo's cable. E servo board. F claw servo's cable. G servo power. E, F and G
still have to move behind the base, out of the arm's reach.*

---

## Status

| | |
|---|---|
| ✅ Works | All parts printed. All four servos wake up and hold the starting pose. The arm moves from the phone page, and the board keeps saved poses and joint corrections through a new upload. 5.06 V measured at the servo board |
| ⏳ Not confirmed yet | Picking up an object. Each joint over its full range. The USB-C screw adapter in the parts list: this build has run from a USB-A cable on a 5 V, 2.3 A wall port so far |
| ❌ Not measured | Lifting capacity, accuracy, repeatability, running time |

## How it works

The arm has the joints you do. The turntable (B) is a waist, then come a
shoulder, an elbow and a hand.

Each servo (F) is a motor, gears, a position sensor and a small driver in one
case. The ESP32 only decides which angle each one should go to. The PCA9685
board then repeats that angle to every servo 50 times a second.

The black lever (G) works like a key: the servo's shaft turns the lever, and
the lever turns the printed part. The bearing ring (H) works like a lazy Susan.
It carries the weight of the arm, so the base servo only has to turn it.

The code also does the arm's geometry in both directions. It can work out where
the hand is from the joint angles, and which joint angles put the hand at a
point. Before each small step it checks that the arm wouldn't hit its own base
or the desk, unless you switch that check off. The math is in
[`kinematics.h`](firmware/starter_arm_pca9685/kinematics.h).

## What you need

**Not in the bill of materials, bring your own:**

- A **USB-C charger that lists 5V 3A**, and a USB-C cable.
- A second **USB cable and port** for the ESP32. A laptop is fine.
- A **multimeter**. You check the servo voltage before anything is connected.
- Small Phillips and flat screwdrivers, and a cable tie.
- **2.4 GHz Wi-Fi**. The ESP32 can't join a 5 GHz network.

No soldering, if your PCA9685 board comes with its pins already on.

> ⚠️ **The servos take 6 V at most.** USB-C adapters for 9, 12 and 20 V look
> the same as the 5 V one and can burn out all four. Measure first.

## Bill of materials

Machine-readable source: [`bom.json`](bom.json). Prices are in US dollars, for
the smallest pack you can buy (PLA by weight), before shipping and tax. They were looked up in
late 2026, so check them before you order.

> **Recommended, not required:** I used the
> [Freenove ESP32-S3 Ultimate Starter Kit](https://store.freenove.com/collections/for-esp32-s3)
> (FNK0082, about $60). It has the board, a breadboard and an extension board that
> labels the pins, and it matches the wiring pictures here. With a starter kit,
> skip items 4 and 5, and check it for jumper wires.

The list below assumes you don't have a kit.

| # | Item | Qty | Price | Notes |
|---|------|-----|-------|-------|
| 1 | MG90S servo, 180 degrees | 4 | about $15 for 4 | Used here: Miuzei, pack of 4, on Amazon. [Waveshare](https://www.waveshare.com/mg90s-servo.htm) sells single ones for about $2.50. The levers (G) and screws come in the bags. A "360 degree" or "continuous" servo won't work |
| 2 | PCA9685 16-channel servo board | 1 | [$7.49](https://shillehtek.com/products/pca9685-16-channel-12-bit-pwm-servo-motor-driver-i2c-for-arduino) | Get one with the pins soldered on, like this one |
| 3 | USB-C socket to 2 screw terminals, 5 V 3 A | 1 | $9.99 for 5 | MEIRIYFA on Amazon, B0H2Q1CMPX |
| 4 | ESP32 board | 1 | [$19.99](https://store.freenove.com/products/fnk0085) | The price is for the Freenove ESP32-S3 used here. Others should work with [the right pins](#mg90s-robot-arm-a-3d-printable-four-servo-desk-arm). Get one with the pins soldered on |
| 5 | Breadboard, 830 holes | 1 | [$5.95](https://www.adafruit.com/product/239) | If your ESP32 covers the holes on both sides, put it across two breadboards |
| 6 | Jumper wires, male to female | 7 | [$3.95 for 40](https://www.adafruit.com/product/826) | 4 to the servo board, 3 to lengthen the claw's cable |
| 7 | Jumper wires, male to male | 4 | [$3.95 for 40](https://adafruit.com/product/759) | Servo power. Centering a servo borrows 3 |
| 8 | PLA, 1.75 mm | 88 g | about $1.60 | Only what the arm uses, at [$17.99 a kilogram](https://3dprintgearlab.com/guides/bambu-lab-filament/) |
| | **Total** | | **about $68** | |

No 5V 3A USB-C charger at home? A 20 W one is about $15 to $20 more.

## Printed parts

| | Part | Qty | Size as printed (mm) | Walls | Infill | File |
|---|---|---|---|---|---|---|
| **A** | Base | 1 | 128 x 127 x 48 | 3 | 20% | `base` |
| **B** | Turntable | 1 | 46 x 46 x 43 | 3 | 30% | `turntable` |
| **C** | Upper arm | 1 | 84 x 21 x 5 | 4 | 30% | `upper-arm` |
| **D** | Forearm | 1 | 102 x 21 x 15.5 | 4 | 30% | `forearm` |
| **E** | Claw finger | 1 | 52 x 20 x 15.5 | 4 | 30% | `claw-finger` |
| **H** | Bearing ring | 1 | 42 x 42 x 3.6 | 3 | 100% | `bearing-ring-3.6` |
| | Lever pocket test (optional) | 1 | 50 x 32 x 5 | 4 | 30% | `lever-pocket-test` |

The base takes about 61 g and the other five parts together about 27 g
(estimates).

### Print settings

Printed on a **Bambu Lab P2S** in PLA, with a 0.4 mm nozzle and 0.2 mm layers.

- **No supports.** The files are already turned the right way up. The base
  prints open side up, so its walls lean outward and nothing hangs in the air.
- The 3MF files carry the walls and infill from the table. **STL files don't**,
  so set them yourself.
- [`all-parts.3mf`](cad/3mf/all-parts.3mf) has all six parts on one 256 mm
  plate. For a second color, print the base on its own.

### Two fits to check first

**The lever pocket.** Servo copies differ a little. Print
[`lever-pocket-test.3mf`](cad/3mf/lever-pocket-test.3mf) first and press a lever
into each pocket, starting at one dot. You want the first one where it lies
flat and doesn't wiggle.

![Lever pocket test piece](photos/lever-pocket-test.png)

*In this picture only: A is the lever, B its toothed end, and C to F are the
pockets, from tightest to loosest.*

The upper arm, forearm and claw finger here use the **two-dot** size, and the
turntable uses the **three-dot** size. If yours needs another size, change the pocket in the
[source files](#make-your-own-version).

**The bearing ring.** The gap under the turntable depends on your servo. If the
turntable rocks, use a taller ring. If the lever can't reach the servo's shaft,
use a shorter one. There are five STL heights: 3.2, 3.6, 4.0, 4.4 and 4.8 mm.

## Files

```
cad/3mf/           Print files with walls and infill set
cad/stl/           Meshes for any slicer, plus five ring heights
cad/step/          STEP, for CAD work and remixing
cad/source/        The parametric design, as text
docs/              Assembly guide with a picture for each step
firmware/          Arduino sketches for the ESP32-S3
photos/            Photos, wiring and step pictures
bom.json           Bill of materials
```

## Wiring

Nothing plugged in while you wire.

![Wiring for all four servos](photos/wiring-all-servos.png)

*The letters in this picture are explained under it and are separate from the
part letters above.*

| Servo board | Goes to |
|---|---|
| GND (side pin) | GND rail |
| SCL | Pin 42 (hole j17) |
| SDA | Pin 41 (hole j18) |
| VCC | 3.3V rail |
| OE and V+ (side pins) | Leave empty |
| Channels 0, 1, 2, 3 | Base, shoulder, elbow, claw. Brown wire on the black pin |
| Green screws, V+ and GND | + and - on the 5 V adapter |

> ⚠️ **Never join the servo supply to the ESP32's 5V rail**, and never run all
> four servos from the ESP32. The two share ground through the GND wire, and
> nothing else.

## Software

Arduino IDE with the ESP32 core 3.x. Nothing else to install.

1. **Center the servos.** Upload
   [`servo_test`](firmware/servo_test/servo_test.ino) and connect
   [one servo at a time](docs/assembly.md#before-you-start-center-every-servo).
   It swings three times and stops at its middle.
2. **Load the arm.** Open
   [`starter_arm_pca9685.ino`](firmware/starter_arm_pca9685/starter_arm_pca9685.ino)
   and upload it with these settings:

   | Tools menu | Setting |
   |---|---|
   | Board | ESP32S3 Dev Module, or the one that matches your board |
   | Flash Size | 8MB, or what your board has |
   | Partition Scheme | 8M with spiffs (3MB APP/1.5MB SPIFFS) |
   | Erase All Flash Before Sketch Upload | Disabled, or it forgets your Wi-Fi and poses |

3. **Put it on your Wi-Fi, once.** There is nothing to type in the code. If the
   board has no network saved, it makes its own, called **Starter arm setup**
   (password `starterarm`). Join it on your phone, open `http://192.168.4.1` and
   enter your network there. The board remembers it.
4. **Open the page.** Go to `http://arm.local` on a phone on the same Wi-Fi. If
   that doesn't open, the Serial Monitor at 115200 shows the address.
5. **Press Wake up.** Keep your fingers clear, because the servos can jump to
   their middles.

### The phone page

![Three ways to steer the arm](photos/phone-page.png)

*In this picture only. The page is the real one from the code, shown here with a
simulated arm.*

- **A** Control type. **3D** and **Hand** move the claw to a place. **Joints**
  turns one joint at a time, by dragging that part of the picture.
- **B** Where the hand goes. Drag to move it, spread two fingers to reach out,
  twist them to turn.
- **C** Green shows how far the hand can reach at this height.
- **D** Grip. **Tighter** and **Looser** move the claw a little, and holding one
  keeps going. When the grip is right, press **Save as grab**. From then on,
  **Grab** closes to exactly that.
- **E** Thumb pads: the left one turns and reaches, the right one lifts and works
  the claw. Turn the phone sideways to make the 3D view full screen.
- **F** The same hand, seen from the side. Drag the blue ring.
- **G** Everywhere the hand can go.

**Poses** saves up to 24 positions and plays them back in order. **Messages**
shows what the arm is doing. **Settings** has the desk and base check, and fine
adjustment for a joint that sits a few degrees off.

> The page has no login. Anyone on your Wi-Fi can open it and move the arm.

### Updates over Wi-Fi (optional)

To upload without the USB cable, make a file called `ota_secret.h` next to the
sketch, with your own password in this one line, and upload once over USB:

```cpp
#define OTA_PASSWORD "pick-your-own"
```

After that the board accepts updates over Wi-Fi, only while the arm is asleep.
In this build, `arduino-cli` couldn't find the board on the network, but
`espota.py` from the ESP32 core worked. `.gitignore` keeps `ota_secret.h` out of
git. Never commit it.

## Assembly

**[The full guide](docs/assembly.md) has a lettered picture for every step**, from
centering the servos to the first move. This is how the arm goes together:

| 1. Base servo | 2. Turntable | 3. Shoulder servo |
|:---:|:---:|:---:|
| [![Base servo](photos/step-1-base-servo.png)](docs/assembly.md#step-1-base-servo) | [![Turntable](photos/step-2-turntable.png)](docs/assembly.md#step-2-turntable) | [![Shoulder servo](photos/step-3-shoulder-servo.png)](docs/assembly.md#step-3-shoulder-servo) |
| Goes in from below, cable out through the notch | Sits on the bearing ring and locks onto the servo | Slides in sideways, cable end at the top |

| 4. Upper arm | 5. Forearm and claw | 6 to 9. Power, wiring, first move |
|:---:|:---:|:---:|
| [![Upper arm](photos/step-4-upper-arm.png)](docs/assembly.md#step-4-upper-arm) | [![Forearm and claw](photos/step-5-forearm-and-claw.png)](docs/assembly.md#step-5-forearm-and-claw) | [![The arm awake](photos/arm-awake.jpg)](docs/assembly.md#step-6-servo-power) |
| Presses onto the shoulder's shaft, level | Two more servos, then the claw finger | Measure 5 V, plug in, press Wake up |

*Tap a picture to open its step, where its letters are explained.*

Before step 1, [center every servo](docs/assembly.md#before-you-start-center-every-servo).
A servo that isn't centered puts its joint on crooked.

## Make your own version

- **STEP files** in [`cad/step`](cad/step) open in Fusion, Onshape, FreeCAD and
  most other CAD programs. `four-servo-arm-assembly.step` is the whole arm in
  position.
- **The parametric source** is in [`cad/source`](cad/source): plain text files
  in Partdown, the CAD language of Claude's 3D Builds. Each starts with its main
  sizes, such as the length of the upper arm and your servo's hole spacing.

If you change a length, change it in `kinematics.h` too, or the arm will be
wrong about where its hand is.

## Known behaviour

Read this before you conclude you assembled it wrong.

- **The arm sinks when it's switched off.** A servo only holds its position
  with power and a signal. Rest the arm on something before you switch it off.
- **It jumps when it wakes up.** Servos can't tell the ESP32 where they are, so
  the first move goes straight to the middle. Hold the arm near that pose, then
  let go.
- **The elbow stops on its way down.** The code keeps the claw 2 mm above the
  desk. Raise the shoulder first, and the forearm has room.
- **It can't reach a small ball lying on the desk everywhere.** With the grip 15
  to 30 mm above the desk, it reaches 75 to 125 mm from the middle of the base
  (calculated). A low stand, such as a bottle cap, helps.
- **The board goes silent on USB.** Unplug the cable between the ESP32 and the
  computer, and plug it back in. If that isn't enough, hold BOOT, tap RST, let
  go of BOOT, and replug.
- **A shoulder that sits 11 mm low means the servo is upside down.** The shaft
  is at the same end as the cable, and the cable end belongs at the top.
- **The servo looks too big for its opening** if you put it in from the wrong
  side. It goes in shaft first, from the side with the lever pocket, with the
  cable left outside.
- **A faint line around the base is normal.** It's where the solid floor ends
  and the thin walls begin.
- **If the ESP32 restarts when several joints move**, suspect the servo supply.
  Four servos straining at once can pull about 2.8 A (estimate).

![Shoulder servo, wrong and right](photos/shoulder-servo-direction.jpg)

*In this picture only: A is the cable end of the shoulder servo, at the bottom
on the left (wrong) and at the top on the right (correct). B is the upper arm, C
a mounting screw and S the servo's shaft.*

## Test data

None yet. The plan is to measure the lift limit, how closely the hand returns
to a saved pose, and the current with all four joints moving. Results will go
in `docs/`.

## License

[CC BY-SA 4.0](LICENSE). Use it, change it, sell it. Give credit and share your
version under the same license.

**No warranty.** Printed parts fail. Don't put this anywhere a failure could
hurt someone, and have someone qualified check the design and wiring before you
rely on it.
