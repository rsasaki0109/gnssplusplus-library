# Half an hour with real receivers

One recording on the ground that says whether the [attitude from several antennas](multi_antenna_attitude.md) works with your receivers, how large
its error is, and whether an [antenna map](multi_antenna_attitude.md#a-map-of-what-the-vehicle-adds) helps. No reference instrument is needed.
What to buy, where to put the antennas and how to set the receivers: [the guide](multi_antenna_hardware.md), up to its step 1.

**So far this ran on simulated recordings only.** If you do it with real ones, the result is news either way:
[tell how it went](https://github.com/rsasaki0109/gnssplusplus-library/issues/new?template=field_test.yml), also if it failed.

<video src="../antenna_field_test.mp4" poster="../antenna_field_test.jpg" controls muted playsinline preload="metadata" width="360" aria-label="A wooden figure holds a board with four antennas above its head. Then the board lies on a taped cross and is turned to the right by a quarter four times, is tilted and turned in the hands while a chart of the directions signals came from fills up, and lies on the cross in four directions again. At the end five checks are good and the error of roll and pitch is 1.5 degrees without a map and 0.5 with it."></video>

[Film](antenna_field_test.mp4) (24 s, no sound), all simulated and sped up: one session, the ninth of those [below](#how-far-to-trust-it), judged by the command. The coloured frames at the end show the
computed attitude with its error made eight times as large. Made with `scripts/promo/field_test/`.

## Take along

- the board with three or four antennas, receivers and computer, all fixed so that nothing moves when you tilt it
- libgnss++ [built](quickstart.md) on that computer and tried once at home, for there may be no network outside
- the measured places of the antennas, and labels on antennas, cables and ports
- tape or chalk, and something with a right angle
- power for an hour

## The half hour

**1. Place (5 min).** Open sky, no wall or car within 10 m, firm and flat ground, such as a slab; its slope does not matter, bumps do. Mark a cross with two lines at a right angle, and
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
good   Recordings:             all complete
good   Signal strength:        all alike
good   Satellites used:        9 in the median
good   Attitude while at rest: 100 % of the epochs
good   Attitude error:         roll and pitch 95 % within 1.5° over 8 times at rest
good   Quarter turns:          heading within 0.5° of them
good   Both rounds alike:      the board leans 0.0° differently in the second
good   Antenna map:            helps: 95 % within 1.5° without, 0.5° with; closer at 8 of 8 times at rest
```

`LOOK` and `WRONG` come with a line on what to check, and with `WRONG` the exit code is 1. Two swapped cables, for example, give no steady attitude.

A board laid down askew shows in `Quarter turns` and does not count for the other figures. `Both rounds alike` finds what changed while the board was in your hands.

If the map helps and both rounds are alike, use `field/result/map.csv` with `--antenna-map` for as long as nothing on the board is moved. If the verdict is `unclear` or `hurts`, do not.

**Keep the folder `field`**, with the measured places and a photo of the board and its surroundings: the recordings can be judged again with a later version.
They hold the place where they were made to some metres. Think of that before you pass them on.

**[Tell how it went](https://github.com/rsasaki0109/gnssplusplus-library/issues/new?template=field_test.yml):** paste `field/result/report.txt`, which holds neither place nor time, and say which receivers and antennas you have.

## How it can know without a reference

The board can only lean as the ground does. The slope is fitted; what is left is error of roll and pitch. The heading is held against the marks, which make every turn 90°.
**One error stays unseen: a wrong heading that is the same in all four directions**, as from antenna places turned a little against the edge of the board. Compare with a map once.
An error of roll and pitch that leans to the same side of the world in all directions passes for the slope of the ground, so the figure can be too small.

The map comes from the minutes in the hands. Without an IMU they show what changes with the direction, but not a constant lean, for the
antennas themselves are the only witness. That lean is the part of the error that turns with the board from mark to mark. For the verdict the lean found in one round is taken
out of the other, so that nothing is judged on what it was made from; the file gets the mean of both. "Helps" needs an error at least 20 % smaller and all times at rest but one closer.

## How far to trust it

Simulated sessions, twelve of each kind, with the truth at hand (`scripts/analysis/study_antenna_field_test.py`). Boards of 0.4 m, GPS and Galileo, places
measured to 2 mm, every antenna with a reflecting surface of its own next to it; or no reflections and exact places, so that no map can help. Median of the errors of roll and pitch that 95 % of the epochs at rest stay below:

| Board | Verdict on the map | Without map: found / true | Another recording: without / with the map |
|---|---|---|---|
| 4 antennas, reflections | helps, 12 of 12 | 1.4° / 1.5° | 1.6° / 0.6° |
| 3 antennas, reflections | helps, 12 of 12 | 2.1° / 2.3° | 2.3° / 0.9° |
| 4 antennas, nothing to correct | unclear, 12 of 12 | 0.6° / 0.6° | 0.6° / 0.6° |

The other recording is of the same board in a good place, facing another way under the same satellites, and has no part in the map.

And with things going wrong as they do outdoors (`--trouble`; ten boards with reflections each, 40 s per direction). The last column is again the other recording in a good place, without the map from
the troubled session / with it, in the median:

| What went wrong | Verdict on the map | What else the command says | Another recording |
|---|---|---|---|
| nothing | helps, 10 of 10 | nothing | 1.4° / 0.6° |
| the board lies some 3° off its marks | helps, 9; unclear, 1 | `Quarter turns`, 10 of 10 | 1.4° / 0.6° |
| antenna 2 drops out again and again | helps, 10 of 10 | `Recordings`, 10 of 10 | 1.4° / 0.6° |
| somebody stands beside the board | helps, 8; unclear, 2 | mostly nothing; the error found is larger, and true | 1.4° / 0.7° |
| a different slope in every direction, by some 0.7° | helps, 4; unclear, 6 | `Both rounds alike`, 9 of 10 | 1.4° / 0.7° |
| antenna 2 is knocked by 14 mm in the hands | helps, 6; unclear, 4 | `Both rounds alike`, 10 of 10 | 1.4° / 1.1° |
| a wall 3 m away | helps, 6; unclear, 3; not judged, 1 | mostly `Both rounds alike` or `Satellites used` | 1.5° / 1.0° |

In 24 sessions with such troubles or none, on boards without reflections of their own, it never said "helps". No "helps" was followed by a larger error in the other recording.
Near a wall the error found was up to 1.9° smaller than the true one: keep away from walls.

Without trouble a single session was off by up to 0.7°, mostly to the good side. The troubles are simple models of ours, the simulation has no antennas that differ by type and no radio noise, and what the
board itself reflects stays the same all the time. Real sessions will be less tidy.
