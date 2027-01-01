# Trying the attitude on real receivers

What to buy, where to put it, and how to get from cables to roll, pitch and heading with
[`gnss multi-antenna`](multi_antenna_attitude.md). Start on the ground with recordings, then live, then fly.

**In a hurry?** [One recording of 13 minutes](antenna_field_test.md) and one command judge the whole thing, with this page up to step 1 as preparation.

**Nobody has done this with this software yet.** The commands were tried on simulated flights, on a real recording of five
antennas from survey receivers, and on u-blox data made up from both, also through simulated serial ports. What a drone's own motors and radios do to the signals is unknown here.

## What you need

| Part | Example | Price seen in December 2026 | Weight |
|---|---|---|---|
| 3 or 4 receivers that give raw carrier phase | u-blox ZED-F9P board: [simpleRTK2B Budget](https://www.ardusimple.com/product/simplertk2b/) or [SparkFun GPS-RTK-SMA](https://www.sparkfun.com/sparkfun-gps-rtk-sma-breakout-zed-f9p-qwiic.html) | about €175, or $260 each | 7 g (SparkFun) |
| 3 or 4 antennas of one type | Helical: [ArduSimple](https://ardusimple.com/product/helical-antenna) or [SparkFun](https://www.sparkfun.com/gnss-multi-band-l1-l2-l5-helical-antenna-sma.html) | about 100, or $120 each | 18 g |
| A small Linux computer with a USB port per receiver | Anything that builds this repository | what you have | |
| A stiff frame or board | Plywood for the first test | | |

That is about €800 to $1150 for three and €1100 to $1550 for four, without computer, cables and shipping. Check the prices, they
change. **Three antennas are enough; the fourth makes it surer and covers for one that fails.**

Only GPS L1 C/A and Galileo E1 are used, so a cheaper receiver for L1 alone would do if it gives raw carrier phase of both. The
receivers need no RTK corrections and no common clock.

## Where to put the antennas

- **Far apart.** A phase error of 1 cm tilts a 0.4 m frame by 1.4° and a 0.9 m one by 0.6°. Start with 0.4 m or more.
- **Never all on one line**, with three as with four: the turn about the line would stay unknown. The corners of a square are good.
- **All alike and turned the same way**: same type, connector to the same side. What the phase centre does is then nearly the same in each and drops out.
- **Free view of the sky, at one height**, above propellers, battery and people's heads. Flat patch antennas want
  [a ground plane of 100 to 150 mm](https://core-electronics.com.au/attachments/localcontent/ZED-F9P_Integration_Manual_994432cec37.pdf); helical ones do not.
- **Away from noise**: USB 3 cables, the computer, motor controllers, transmitters.
- **Rigid.** An arm that bends by 5 mm looks like a tilt of 0.7° at 0.4 m.

To compare places for your own vehicle on simulated flights, before anything is built:

```bash
gnss antenna-layout --size 0.5x0.4 --open     # room for antennas: 0.5 m front to rear, 0.4 m side to side
gnss antenna-layout --size 1.8x1.2 --motion level --layout "mine:0.9,0,0;-0.9,0.4,0;-0.9,-0.4,0"
```

It solves the same flights with every layout, with and without an IMU: under open sky, with five satellites, and with the
antenna missing that hurts most. The page names the fewest antennas that keep `--target-deg` (1° unless given) throughout.
For 0.5 m by 0.4 m, 12 flights, tilts to about 30°, angle error that 95 % of the epochs stay below:

| Layout | With IMU: open sky / five satellites / one broken | Without IMU: the same |
|---|---|---|
| 2, diagonal | 0.58° / 0.73° / 1.20° | no attitude |
| 3 of the corners | 0.54° / 0.64° / 0.76° | 2.6° / 3.4° (43 % of the epochs) / none |
| 4, half as far apart | 0.61° / 0.80° / 0.76° | 3.9° / 4.8° / 6.9° |
| 4 corners | 0.54° / 0.59° / 0.60° | 1.9° / 2.2° (73 %) / 3.2° |

So with an IMU three are enough here and the distance matters little; without one, take four and put them as far apart as you can.
The table is for GPS alone. `--systems gps+galileo` adds Galileo: 18 satellites instead of 10, and 10 instead of five with a poor sky.
It mostly helps with a poor sky and without an IMU, where three antennas in the corners then have an attitude at every epoch instead of 43 %
(3.2°), and four instead of 73 % (1.9°). Under an open sky it changes little (four without an IMU 1.9° to 1.7°, no gain with one): there
the reflections off the vehicle itself dominate, and more satellites do not average them out. With no such reflection simulated, four
antennas without an IMU reach 0.9° with GPS and 0.8° with both.

Motor noise, reflections off buildings and a frame that bends are not simulated: expect more on a real vehicle.

<video src="../antenna_layout.mp4" poster="../antenna_layout.jpg" controls muted playsinline preload="metadata" width="360" aria-label="A drone above a town aims a beam at a round target 50 m away. With four antennas close together the hits lie up to 4 m off, with four in the corners and with three they gather nearer the middle, with two there is no attitude, and with three and an IMU all hits are at the middle"></video>

[Film](antenna_layout.mp4) (20 s, no sound): five of these layouts aim at a target 50 m away by their computed attitude, all on the same part of one simulated
flight at three times its speed. The hits are at true scale. The figures shown are those of all 12 flights, so the hits of this one part spread less.
The town is only a background. Building outlines and heights: Project PLATEAU (Shinjuku, Tokyo), MLIT, modified, CC BY 4.0; the rest of it is made up.
Made with `scripts/promo/antenna_layout/`.

Measure the places from any one point of the vehicle to 2 or 3 mm: **x forward, y left, z up**, in metres. On a 0.4 m square
around the centre the front left one is `0.2,0.2,0`. Label receivers and cables, for swapping two is the easiest mistake to make.

## Step 1: record on the ground

Set every receiver the same, in u-center or with `ubxtool`, and save it to flash:

| Setting | Value |
|---|---|
| `CFG-RATE-MEAS` | 200 ms (5 a second) |
| `CFG-RATE-TIMEREF` | GPS |
| `CFG-MSGOUT-UBX_RXM_RAWX_USB` | 1 (the raw measurements) |
| `CFG-MSGOUT-UBX_RXM_SFRBX_USB` | 1 (the orbits, one receiver is enough) |

Put the board outdoors, away from walls, on something you can turn. Record 10 minutes: 5 at rest, a turn by 90°, 5 at rest again.
The names below `by-path` stay with the USB port, while `ttyACM0` may change.

```bash
ls /dev/serial/by-path/
i=0
for port in <port of 1> <port of 2> <port of 3>; do
    i=$((i+1)); stty -F "$port" raw -echo; cat "$port" > ant$i.ubx &
done
sleep 600; kill $(jobs -p)
```

## Step 2: compute

```bash
gnss convert --format ubx --input ant1.ubx --obs-out ant1.obs --nav-rinex-out nav.rnx --quiet
gnss convert --format ubx --input ant2.ubx --obs-out ant2.obs --quiet
gnss convert --format ubx --input ant3.ubx --obs-out ant3.obs --quiet

gnss multi-antenna --nav nav.rnx --out attitude.csv \
    --obs ant1.obs --antenna 0.2,0.2,0 \
    --obs ant2.obs --antenna 0.2,-0.2,0 \
    --obs ant3.obs --antenna -0.2,-0.2,0
```

The last line says at how many epochs there is an attitude. The clocks of these receivers run freely and their time tags are off by whole
milliseconds; the command takes that out. The same files also go into [the browser](https://rsasaki0109.github.io/gnssplusplus-library/app/drone.html), once
the site has this version.

## Step 3: is it right?

| Check | Good | If not |
|---|---|---|
| Epochs with an attitude, at rest under open sky | more than 95 % | Swapped cables, wrong places, a wall nearby, or `satellites` below 6 |
| Scatter at rest, 95 % | 2 to 3° in roll and pitch on 0.4 m, and no jumps of more than 10° | Reflections, a loose antenna, noise |
| Roll and pitch on a level | within about 3° of 0; turn the board by 180° and the sign of a real tilt changes, that of an antenna error does not | Heights measured wrongly, antennas not turned alike |
| Turn by 90° | heading changes by 90° within 1 or 2° | Places wrong, or x and y mixed up |
| Turn to the right | heading grows | y is left, not right |
| Heading along a road or wall | that of the map: true north, not magnetic | Places turned by 90° or 180° |
| Leave one of four antennas out | the same attitude within 2 or 3° | That antenna or its place |

"Good" is what the simulated flight and the real recording give ([there](multi_antenna_attitude.md#one-real-recording) three
antennas gave an attitude at 94 to 96 % of the epochs and with four or five at 99.7 % or more), not a promise.

## Step 4: live

The settings of step 1 stay. `--ubx` reads each receiver as it is, orbits included:

```bash
gnss attitude-view --open --save live.csv \
    --ubx "serial://<port of 1>?baud=460800" --antenna 0.2,0.2,0 \
    --ubx "serial://<port of 2>?baud=460800" --antenna 0.2,-0.2,0 \
    --ubx "serial://<port of 3>?baud=460800" --antenna -0.2,-0.2,0
```

The top of the page is the [connection check](multi_antenna_attitude.md#connection-check): satellites and signal strength of every
receiver, and what to do when a cable is loose or two are swapped. Go on when it says that all is good. Then check the heading once
against a map, for cables that are all moved on by one it cannot see.

**The first attitude takes about half a minute**: a GPS satellite sends its orbit once in 30 s. Wait a minute or two at rest before moving, until
the column `satellites` stops growing; a satellite whose orbit has not come is not used. With `--nav nav.rnx` from step 2, less than two hours
old, it starts at once. The page says how many orbits are there.

A receiver that sends RTCM 3 instead goes in with `--obs`. The ZED-F9P has no orbits in it, so it needs `--nav`, and
MSM7 messages (1077, 1097), not MSM4, which has no Doppler; motion and an IMU need it.

To try the [map of what the vehicle adds](multi_antenna_attitude.md#a-map-of-what-the-vehicle-adds), add `--antenna-map-out map.csv` here, turn and tilt the vehicle until the page
says that it is enough, and end with Ctrl-C. The next time add `--antenna-map map.csv` instead. Compare with and without: on real signals it is little tested.

Tilt the board by hand and watch the page. In `live.csv`, `antennas` should be 3 in every row and `latency_ms` small; if one is often missing, raise `--max-wait-ms`.

## Step 5: on the drone

1. **Motors off**, then **motors running and the drone tied down**, propellers off. Compare `S1C` in the `.obs` files: a drop of more than about 3 dB-Hz is interference.
   Move antennas and cables until it is gone.
2. **Fly low and record only.** Do not let an autopilot steer by this attitude. Keep its own next to it and compare afterwards.
3. **Then add an IMU** (`--imu`). It carries the attitude through tilts that hide satellites and roughly halves the error in the simulation. Its samples
   need GPS time, for example from the pulse per second of a receiver, and the drone stands still for the first 2 s. [Set it up](#setting-up-the-imu) against the shaking of the rotors first.

## Setting up the IMU

Rotors shake an IMU, and one that is read at single moments turns fast shaking into slow turns that are not there ([why](multi_antenna_attitude.md#rotors-that-shake-the-imu)).
**The values below come from the makers' documents; none of these IMUs was tried with this software.**

**1. Shake it less.** From [ArduPilot](https://ardupilot.org/copter/docs/common-vibration-damping.html): balance the propellers, rest the board on soft pads at its four
corners, do not press it down with a tight strap, and use few, flexible wires. Do not put dampers under the motor arms. Our own advice: keep antennas and IMU on the same stiff part, for a soft mount also lets the IMU turn against the antennas.
Then [measure](https://ardupilot.org/copter/docs/common-measuring-vibration.html): below 30 m/s² is normally acceptable, above 60 m/s² nearly always a problem there.

**2. Take means, not moments.** Best is the mean over the whole time between two samples. Two ways:

- **The IMU does it:**

| IMU | Setting for 200 samples a second |
|---|---|
| Analog Devices [ADIS16470](https://docs.rs-online.com/ac83/A700000008454000.pdf) (Rev. C, p. 12 and 27) | `DEC_RATE` = 9: averages 10 of its 2000 samples a second. As delivered it is 0, no averaging |
| VectorNav [VN-200](https://www.navtechgps.com/wp-content/uploads/assets/1/7/VN200UserManual_UM004_080514.pdf) (UM004, 2.02, register 85) | acceleration and gyro window 4, mode 3: averages 4 of its 800 samples a second. Or divide delta theta and delta velocity (register 80) by their delta time |
| Xsens [MTi 10 and 100](https://www.xsens.com/hubfs/Downloads/usermanual/MTi_usermanual.pdf) (MT0605P 2020.A, 3.5.2 and 5.8) | `RateOfTurn` and `Acceleration`, which come from its integration at a high rate. Not `RateOfTurnHR`, `AccelerationHR` or the raw output |

- **Your microcontroller does it:** read a plain IMU chip 1000 or 2000 times a second and write the mean of every 5 or 10 readings.

**3. If the chip must run at 200 Hz, use its filter.** What these call a low-pass filter is no mean, and it delays the data:

| Chip | Gyro | Accelerometer | Delay |
|---|---|---|---|
| Bosch [BMI088](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi088-ds001.pdf) (1.9, 4.4 and 5.5.6) | `GYRO_BANDWIDTH` 0x04: 23 Hz (0x06: 64 Hz) | `ACC_CONF` OSR4: 20 Hz (normal: 80 Hz) | not in the tables we read |
| TDK [ICM-42688-P](https://invensense.tdk.com/products/icm-42688-p/) (DS-000347 1.9, 5.5 and 14.40) | `GYRO_ACCEL_CONFIG0` 0x55: 23.8 Hz (as delivered 0x11: 92.3 Hz) | the same register | 12.9 ms (as delivered 5.1 ms) |

**4. Give every sample the time of its middle.** A mean over 5 ms belongs 2.5 ms before its end, a filtered value its delay earlier.

What that does, **simulated**: 12 vehicles shaking at 30 m/s², IMU at 200 Hz, its samples 1 ms after the GNSS epochs
(`scripts/analysis/study_vibration.py --first 401 --offset-ms 1 --cases samples means filter timed`). Error of 95 % of the epochs; the antennas alone have 1.76°:

| IMU | Error |
|---|---:|
| No vibration | 0.42° |
| **Means** | **0.44°** |
| Filter 23 Hz, time corrected | 0.43° |
| Filter 47 Hz, time corrected | 0.55° |
| Filter 64 Hz, time corrected | 0.80° |
| Filter 99 Hz, time corrected | 1.96° |
| Filter 23 Hz, time not corrected | 1.37° |
| Moments | 8.84° |

So take means, or a strong filter with corrected times. The filters are modelled as Butterworth filters of 2nd order, which the makers do not promise.
Use a version of this software from 2027 on: before, samples between the GNSS epochs let vibration back in, and means gave 5.76° here.

### Did it work?

```bash
gnss imu-check --imu flight.csv         # a recording that begins with 2 s at rest
gnss imu-check --imu tied.csv --tied    # the vehicle fixed to the ground while the motors ran
```

Or [in the browser](https://rsasaki0109.github.io/gnssplusplus-library/app/imu.html), with charts; the file is not sent anywhere.

<video src="../imu_check.mp4" poster="../imu_check.jpg" controls muted playsinline preload="metadata" width="360" aria-label="A drone with four antennas strapped to a roof, its rotors running up. With one IMU a line frame for the computed attitude tilts off the drone by up to 4.4 degrees, with another it stays within 0.8. Then the recordings of both are dropped on the web page, which calls the first not fit and the second fine."></video>

[Film](imu_check.mp4) (22 s, no sound), all simulated: the two example recordings of the page, and the attitude that `gnss multi-antenna` computes with them and four antennas.
The shaking is drawn larger in all scenes with the drone, the computed attitude as it is. Building shapes: MLIT Project PLATEAU (Shinjuku), modified, CC BY 4.0; the roof and the
rest of the town are made up. Made with `scripts/promo/imu_check/`.

Every point is judged `good`, `care`, `bad` or `unknown`:

| | Any recording | With `--tied` |
|---|---|---|
| Missing samples, times that jump or are those of arrival | yes | yes |
| Units of the accelerometer, z up | yes | yes |
| Strength of the vibration that is in the data | yes | yes |
| Gyro off while the motors run | unknown | yes |
| Vibration that comes out as slow turns | unknown | yes |

For `--tied`: 10 s without motors, then slowly up to the highest speed you will fly with in some 40 s, then 10 s without. **Propellers off first**; that shows what the
motors' currents do to the gyro. The blades shake only with propellers on: do that only on a rig that surely holds, with nobody near it. Without one, leave the last point unknown.
If the motors hardly shake the IMU, `--motors 10,50` says when they ran.

How often it is right, **simulated**: 24 drones, IMU at 200 Hz, rotors up to 120 turns a second (`scripts/analysis/study_imu_check.py --first 201 --vehicles 24`). Verdicts on slow turns:

| IMU, vibration | good | care | bad | unknown |
|---|---:|---:|---:|---:|
| Moments, 15 m/s² | 0 | 1 | 23 | 0 |
| Moments, 30 m/s² | 0 | 0 | 24 | 0 |
| Means, 15 m/s² | 23 | 1 | 0 | 0 |
| Means, 30 m/s² | 22 | 2 | 0 | 0 |
| Filter 99 Hz, 30 m/s² | 0 | 6 | 18 | 0 |
| Filter 64 Hz, 30 m/s² | 2 | 19 | 3 | 0 |
| Filter 23 Hz, 30 m/s² | 0 | 1 | 0 | 23 |

A gyro 1 deg/s off got `care` and one 3 deg/s off `bad` every time, one 0.3 deg/s off `good`.

- **It only holds for the speeds in the recording.** With rotors up to 80 turns a second the same IMU that gives moments got `good` in 23 of 24 at 15 m/s²: trouble starts where the blades
  pass about as often as the IMU is read.
- **Run the motors up slowly.** In 26 s instead of 40 s, 3 of 12 IMUs that give moments got only `care` at 15 m/s².
- `unknown` with a strong filter: so little vibration is left in the data that it could also have been a calm motor.
- Not tried on a real drone. The simulated one shakes as in the air, not as on a rig.

In flight `multi-antenna` and `multi-antenna-live` also warn of an IMU that [does not fit the antennas](multi_antenna_attitude.md#rotors-that-shake-the-imu), on the live page too; they miss weaker vibration.

Follow the flight rules of your country.
