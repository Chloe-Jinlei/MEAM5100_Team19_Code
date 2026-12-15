# Drive controller

Open Drive_ESP32_WROOM_ViveCube_S3Web.ino with all sibling files present.
Board: ESP32 Dev Module; Arduino ESP32 core 3.3.12; Pololu VL53L0X 1.3.1.
This controller owns the motors, encoders, ToF sensors, Wi-Fi interface, wall patrol,
and stand-alone Vive point navigation. S3 tasks command it through UART sessions.
See the root README.txt for current build commands, calibrations and package limitations.

## Historical wall-patrol development (English summary)
Older embedded notes described WP08 through WP12; those are not current parameters.
The progression separated telemetry failures from no-echo measurements, corrected the
front sensor mounting offset to 0 mm, added compact edge traversal, adaptive wall
reacquisition and recovery, and retained turn-heading references across recovery.
Historical front calibration anchors were raw 50/101/223/317.5 to 50/100/200/300 mm.
The right-front corner sensor cannot certify clearance across the entire robot width.
Later continuous arcs and encoder-based recovery replaced earlier stop-turn sequences.
Use wall_patrol.h and original_wall_patrol.h for actual compiled behavior.
Sensor validity and no echo are different conditions; no echo is not proven free space.
Encoder motion can occur during wheel slip and is not proof that the chassis escaped.
Earlier host-only validation notes do not establish current hardware performance.
