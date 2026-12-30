# Half an hour with real receivers

One recording on the ground that says whether the [attitude from several antennas](multi_antenna_attitude.md) works with your receivers, how large
its error is, and whether an [antenna map](multi_antenna_attitude.md#a-map-of-what-the-vehicle-adds) helps. No reference instrument is needed.
What to buy, where to put the antennas and how to set the receivers: [the guide](multi_antenna_hardware.md), up to its step 1.

**So far this ran on simulated recordings only.** If you do it with real ones, the result is news either way.

<video src="../antenna_field_test.mp4" poster="../antenna_field_test.jpg" controls muted playsinline preload="metadata" width="360" aria-label="A wooden figure holds a board with four antennas above its head. Then the board lies on a taped cross and is turned to the right by a quarter four times, is tilted and turned in the hands while a chart of the directions signals came from fills up, and lies on the cross in four directions again. At the end five checks are good and the attitude error is 1.5 degrees without a map and 0.6 with it."></video>

[Film](antenna_field_test.mp4) (24 s, no sound), all simulated and sped up: one session, the ninth of those [below](#how-far-to-trust-it), judged by the command. The coloured frames at the end show the
computed attitude with its error made eight times as large. Made with `scripts/promo/field_test/`.

## Take along

- the board with three or four antennas, receivers and computer, all fixed so that nothing moves when you tilt it
- the measured places of the antennas, and labels on antennas, cables and ports
- tape or chalk, and something with a right angle
- power for an hour

## The half hour

**1. Place (5 min).** Open sky, no wall or car within 10 m, firm and fairly level ground; the slope does not matter. Mark a cross with two lines at a right angle, and
two edges of the board, so that you can lay it down along the lines in four directions, always on the same spot.

**2. Connections (5 min).** Start `gnss attitude-view` with your ports as in [step 4](multi_antenna_hardware.md#step-4-live) and wait until it says that all is good. End it with Ctrl-C: the ports
have to be free for the recording.

**3. Record (13 min).** Start this, with your ports, then do what the table says. Stay low and off to one side while the board lies still.

```bash
mkdir -p field; i=0
for port in <port of 1> <port of 2> <port of 3> <port of 4>; do
    i=$((i+1)); stty -F "$port" raw -echo; cat "$port" > field/ant$i.ubx &
done
sleep 900; kill $(jobs -p)
```

| Minutes | Do |
|---|---|
| 0 to 1 | Lay the board down, wait |
| 1 to 5 | **First round.** 60 s still, a quarter turn **to the right**, 60 s still, and so on: four directions |
| 5 to 8 | **In the hands.** Hold it from below, above your head if you can. Turn it slowly all the way round a few times and tilt it meanwhile by 20 to 30° to every side |
| 8 to 12 | **Second round.** Back on the marks: the same four directions, 60 s each, always to the right |

**4. Judge (1 min).** x is forward, y left, z up, in metres:

```bash
gnss antenna-field-test --out field/result \
    --ubx field/ant1.ubx --antenna 0.2,0.2,0 \
    --ubx field/ant2.ubx --antenna 0.2,-0.2,0 \
    --ubx field/ant3.ubx --antenna -0.2,-0.2,0 \
    --ubx field/ant4.ubx --antenna -0.2,0.2,0
```

## What it says

A simulated board of 0.4 m, with places measured to 2 mm:

```text
good   Signal strength:        all alike
good   Satellites used:        9 in the median
good   Attitude while at rest: 100 % of the epochs
good   Attitude error:         95 % within 1.7° over 8 times at rest
good   Antenna map:            helps: 95 % within 1.7° without, 0.8° with; closer at 8 of 8 times at rest
```

`LOOK` and `WRONG` come with a line on what to check, and with `WRONG` the exit code is 1. Two swapped cables, for example, give no steady attitude.

If the map helps, use `field/result/map.csv` with `--antenna-map` for as long as nothing on the board is moved. If the verdict is `unclear` or `hurts`, do not.

**Keep the folder `field`**, with the measured places and a photo of the board and its surroundings: the recordings can be judged again with a later version.
They hold the place where they were made to some metres. Think of that before you pass them on.

## How it can know without a reference

The board can only lean as the ground does, and the marks make every turn 90°. The slope and the first direction are fitted; what is left is error, of roll and pitch in full.
**One error stays unseen: a wrong heading that is the same in all four directions**, as from antenna places turned a little against the edge of the board. Compare with a map once.

The map comes from the minutes in the hands. Without an IMU they show what changes with the direction, but not a constant lean, for the
antennas themselves are the only witness. That lean is the part of the error that turns with the board from mark to mark. For the verdict the lean found in one round is taken
out of the other, so that nothing is judged on what it was made from; the file gets the mean of both. "Helps" needs an error at least 20 % smaller and all times at rest but one closer.

## How far to trust it

Simulated sessions, twelve of each kind, with the truth at hand (`scripts/analysis/study_antenna_field_test.py`). Boards of 0.4 m, GPS and Galileo, places
measured to 2 mm, every antenna with a reflecting surface of its own next to it; or no reflections and exact places, so that no map can help. Median of the errors that 95 % of the epochs at rest stay below:

| Board | Verdict on the map | Without map: found / true | With map: found / true |
|---|---|---|---|
| 4 antennas, reflections | helps, 12 of 12 | 1.5° / 1.6° | 0.7° / 0.7° |
| 3 antennas, reflections | helps, 12 of 12 | 2.2° / 2.3° | 0.9° / 1.0° |
| 4 antennas, nothing to correct | unclear, 12 of 12 | 0.7° / 0.6° | 0.7° / 0.6° |

A single session is off by up to 0.6°, mostly to the good side, for the constant error of the heading is not seen. The simulation has no walls, people, cables, or
antennas that differ by type, and its reflections stay the same all the time. Real ones will be less tidy.
