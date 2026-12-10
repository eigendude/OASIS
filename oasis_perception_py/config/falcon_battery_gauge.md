# Falcon battery gauge

The perception launch leaves the battery gauge disabled on all hosts.
When enabled on MegaPegasus, the reader uses Station’s 640×480 JPEGs on
`/oasis/station/sd/image_raw/compressed` and publishes
`sensor_msgs/msg/BatteryState` on `/oasis/falcon/visual_battery_state`.
The message carries the original camera header. Its percentage is the
fraction of the four physical bars that are lit. Two steady bars indicate
50%. Voltage and capacity are unknown.

From a shell with the OASIS ROS environment loaded, show each fresh reading:

```sh
PYTHONUNBUFFERED=1 ros2 topic echo /oasis/falcon/visual_battery_state sensor_msgs/msg/BatteryState --field percentage |
  awk '/^[0-9]/ { printf "%.0f/4 bars (%.0f%%)\n", 4*$1, 100*$1; fflush() }'
```

The publisher requires three agreeing camera exposures within the same
track. Losing sight of the housing, an ambiguous count, or a gap over
250 ms breaks confirmation. New subscribers wait for a fresh reading.
Displays should expire old camera stamps when the train leaves.

## How the image becomes a count

1. Match the pack housing across the frame in the red channel. The four
   LEDs and their halo are masked out of every reference. The winning
   housing gives the first LED position, pitch, and direction of the
   strokes. A competing housing at another location vetoes the frame.
2. Sample the whole aperture and its unlit margins in those coordinates.
   Fit one, two, three, and four adjacent copies of the measured footprint
   of one LED. Fitting in green preserves detail where red saturates.
   Fitting gain and offset compensates for the room lights. The winning
   count must beat the next count, fit every sampled part of the aperture,
   and have amber contrast above the local background. The same fit handles
   resolved and overlapping bars.
3. Confirm across source timestamps and publish the indicated count × 25%.
   A fully dark aperture on a registered housing is evidence of a possible
   flash phase. Darkness alone produces no reading.

## Reproduce the spatial calibration

The 46 KB `falcon_battery_gauge.npz` contains housing references, two
projection vectors per view and a measured single-emitter image per view.
The first physical emitter is the lower-left one. The upper-right lit
emitter disappeared in the recorded three-to-two transition.

`falcon_battery_samples.csv` identifies 60 native exposures across seven
views from the center to the lower-right side of Station’s picture. Each
row gives the recording, camera timestamp (ns), first emitter center,
neighboring-emitter pitch vector, center-to-stroke-tip vector (all in
source pixels), and observed count. The six original views have six exposures each. The final-bar view has
24 exposures of the lit emitter across the room-light cycle. The calibration
takes their median normalized aperture and fits one emitter whose repeated
copies reproduce the observed row. Four lit bars are extrapolated from
that measured spacing and have been exercised with synthetic images.

With the OASIS Python environment loaded, run from the repository root:

```sh
PYTHONPATH="$PWD/oasis_perception_py${PYTHONPATH:+:$PYTHONPATH}" python3 \
  oasis_perception_py/scripts/calibrate_battery_gauge.py \
  oasis_perception_py/config/falcon_battery_samples.csv \
  "$HOME/.local/state/oasis/falcon-battery-vision" \
  /tmp/falcon_battery_gauge.npz
```

Use complete acquisition runs for evaluation. Record the physical count
and score incorrect publications, correct publications, and silence
separately. Include a moving pass, time spent parked across the room-light
cycle, a covered outer LED and an exit from view.

## Empty and steady one-bar indications

Station first saw the last bar switch off at camera timestamp
1796905225.363366330 on December 10, 2026. Successive rising edges over
413 cycles gave 1.013 Hz. At 15 frames per second the observed periods
were 0.933–1.000 s. Individual on and off intervals were 0.466–0.533 s
in the calibration cycles. The first falling edge followed a long steady
one-bar interval. A separate 45-second recording was reserved for replay.

The disabled MegaPegasus configuration specifies a minimum and maximum period of
0.86 and 1.08 s and a minimum phase of 0.39 s. These bounds allow roughly
one exposure of uncertainty on the measured edges. The parameters are
`flash_min_period_s`, `flash_max_period_s` and `flash_min_phase_s`.
For another gauge with unknown timing, leave all three at zero. To
recalibrate, record consecutive rising and falling edges with the original
camera timestamps and reject intervals with missing exposures.

A continuous, resolved first bar beyond the maximum period indicates
25%. Two complete matching periods indicate 0%, published on confirmed
lit exposures. Sustained darkness produces silence. An unreadable frame
also produces silence. A gap longer than half the shortest phase breaks
the low-level track. Adjacent emitters can merge at the centered limit.
The low-level reading requires a projection where the first two slots are
separated by at least one half-stroke across their long axes.
