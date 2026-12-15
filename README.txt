MEAM5100 TEAM 19 - SINGLE-PAGE ENGLISH CONTROL UI
Packaged 2026-12-15. All-English, single-page UI based on the latest maintained robot code. Robot control logic unchanged.

1. CONTENTS
s3_integrated/ : ESP32-S3 task controller, complete sketch and local headers/sources.
  Camera interface + patched SSCMA library, Vive decoder, Beacon detection, TopHat,
  gripper/attack arm, low/high scoring, automatic missions and S3 web pages.
Drive_ESP32_WROOM_ViveCube_S3Web/ : complete WROOM drive sketch and web assets.
  Motor/encoder control, ToF calibration, wall following, Vive navigation, UART and web UI.
libraries/ : ArduinoJson 7.4.3 and Pololu VL53L0X 1.3.1, including supplied licenses.
tests/ : existing host-side arrival, mission and waypoint test sources.
firmware/S3/ : unchanged, previously validated English S3 build.
firmware/WROOM/ : newly compiled single-page UI build and flash_args.
screenshots/ : 17 offline preview screenshots and an overview.
camera_model/ : explains the missing Grove model/training assets.
SOURCE_PROVENANCE.json : base revision, changed firmware files and file hashes.
SHA256SUMS.txt : checksums for packaged files (excluding this checksum file itself).

2. OPEN IN ARDUINO IDE
S3: s3_integrated/s3_integrated.ino
Drive: Drive_ESP32_WROOM_ViveCube_S3Web/Drive_ESP32_WROOM_ViveCube_S3Web.ino
Keep each .ino together with all sibling files; do not submit/open just the .ino alone.
Install esp32 by Espressif Systems version 3.3.12 in Boards Manager.
S3 board: ESP32S3 Dev Module; USB CDC On Boot: Enabled.
Drive board: ESP32 Dev Module.
Copy the two library folders into the Arduino sketchbook libraries directory if needed.
The modified camera library is already local: sscma_local.h/.cpp. Do not replace it with
an unmodified external SSCMA library; the local version includes the receive-buffer fix.

3. ARDUINO CLI BUILD
arduino-cli compile --fqbn esp32:esp32:esp32s3:CDCOnBoot=cdc --libraries libraries s3_integrated
arduino-cli compile --fqbn esp32:esp32:esp32 --libraries libraries Drive_ESP32_WROOM_ViveCube_S3Web
Compiler tools and the ESP32 board package are installed separately, not bundled here.

4. FINAL PACKAGED BEHAVIOR
Low goal A only for automatic low scoring. Waypoints: (4978,4198), (3011,4150),
then white-line adjustment area. Final taught low pose: L(1834,3501), R(1815,3788).
Final axle tolerance: X/Y each +/-100 mm; heading tolerance 15 degrees.
Waypoint arrival and return tolerance remain 60 mm.
High release pose: L(4626,3155), R(4932,3186), midpoint (4779,3170.5).
High release revision: 2026120904. High gripper lowering angle: 0 degrees.
High uphill crest coordinates, wall-following and other motion logic remain unchanged.
Beacon: 25 Hz selects low A, 662 Hz selects high. Score / Grab + Score are available.
Three-cube task reuses low scoring and returns to the captured start pose between rounds.
The S3 version string still reads low-waypoints-20261209-r2; use the above calibration
values and SHA256 hashes to distinguish later calibration/tolerance updates.
Source code and archived binaries represent the latest versions maintained in this chat.
Packaging does not confirm which firmware or saved NVS settings are currently on the robot.

5. WEB
Drive Wi-Fi password in code: MEAM5100Lab4. AP is configured for one client.
http://192.168.1.117/              home
http://192.168.1.117/s3/goal       low goal
http://192.168.1.117/s3/hpatrol    high goal
http://192.168.1.117/s3/mission    Beacon and three-cube tasks
Actual host address depends on the running board configuration.

6. SINGLE-PAGE WEB UI
Open http://192.168.1.117/ and check the badge SINGLE PAGE / 2026.12.15.
All 13 sections remain on one scrolling page, with numbered jump navigation:
Match, Manual driving, Arm/Gripper, Vive, Wall patrol, Low goal, High goal,
Beacon, Automatic scoring, Grab settings, Camera, Run logs, System status.
Tools load inline as they enter view and retain their state when scrolling.
The frames share one request queue. STOP ALL remains fixed at the bottom.
Individual tool URLs remain available for compatibility.
High-goal and mission HTML are now served by the drive; data/commands still
use the existing S3 handlers. High-goal query requests are not intercepted.
This UI update is on the WROOM drive board. The included S3 source and binary
are identical to the preceding English submission. No boards were flashed.

7. VALIDATION AND LIMITATIONS
English packaging validates source changes, text and compressed assets, build results, and ZIP integrity. No boards were flashed and no hardware run was performed.
Previously saved runtime NVS settings are not exported from hardware.
The Grove trained model and dataset are NOT included because their files were not found.
Camera interface code IS included. Add the trained model separately if required for submission.
LANGUAGE UPDATE
All project code comments, UI labels and filenames use English. Embedded gzip web assets
are translated as well. Historical drive documentation is consolidated into clearly
labeled English summaries; source files remain the authority for current behavior.
Third-party licenses are retained. See VALIDATION.txt for build and language checks.

WEB ASSET REGENERATION
Run python tools/build_web_assets.py after editing web_assets_source/*.html.
HTML/CSS/JS sources generate the eight compiled drive pages. The high-goal and
mission HTML sources are regenerated from the S3 headers on each web build. The standalone
drive homepage.html is a historical editable snapshot and is not used directly by
the asset generator. S3 raw-string pages remain inside their respective headers.
