# Vive mounting correction and single-point navigation

VIVE_SENSOR_SPACING_MM = 185; VIVE_RIGHT_AHEAD_MM = 10.
The default reference is the receiver midpoint; the default heading offset is about -3.1 degrees.
Straight-line calibration compares measured heading to mounting geometry and estimates
normal/mirrored turn sign. Automatic turn-sign correction is retained.
The page shows left/right coordinates, validity, midpoint, heading, separation and units/mm.
Local units/mm is estimated from receiver separation divided by 185 mm.
Go to accepts one point without replacing the saved three-point list.
Serial at 115200 with newline: g 4012 3550 goes to that point; s stops; p prints pose/status.
Historical simulations reported 32 mounting-specific cases plus the earlier 128 cases.
These are historical reported checks, not newly performed hardware tests.
Earlier debugging disabled TopHat enforcement. Inspect S3LINK_ENFORCE, TEST_WITHOUT_TOPHAT
and runtime bypass in the packaged source; translation does not change them.
See WP18_VIVE_NOTES.md for calibration and limits.
