# Vive point navigation

Left Vive output: S3 GPIO11; right: GPIO12. Use 3.3 V logic and common ground.
S3 tracking updates at 20 ms and sends VV frames at up to one per 40 ms.
VV,lx,ly,rx,ry,flags*HH contains raw timing coordinates; flags bit 0/1 mark left/right validity.
The drive computes midpoint, heading, reference offsets and point-following commands.
Turn/drive hysteresis uses 35/12 degrees; heading correction is proportional during travel.
The standalone navigation defaults include radius 80 raw units, cruise 650 counts/s,
turn 380 counts/s and PWM limit 70%. Parameters can be saved and differ at runtime.
Brief pose losses reuse the last sample for up to 350 ms, then stop; 4 s loss faults.
Teach heading by recording a start pose, driving straight 30-60 cm, and finishing calibration.
Save calibration after checking heading and turn sign. Optional reference offsets move the
controlled point relative to the receiver midpoint. NVS normally survives application updates.
Enter up to three points or use Here to record the current pose; Go visits them in sequence.
Stop cancels motion. Basic point navigation has no general obstacle-aware route planner.
Timing units are not centimeters; local scale changes across the field.
Historical host simulations covered mirrored axes, turn signs, noise, dropouts and wheel bias;
the original notes reported 128 successful scenarios. Those historic harnesses are not
all bundled here and that result is not a new hardware validation.
