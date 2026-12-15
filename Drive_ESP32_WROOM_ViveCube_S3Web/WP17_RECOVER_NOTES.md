# WP17 recovery and telemetry - historical notes

Encoder-based jam recovery addresses low ramp lips that can sit below the ToF view.
Recovery uses a straight push, then a small approach-angle change and retry when needed.
Motion transitions have a grace period; retry counts and time limits bound recovery.
Telemetry includes unstick and ustry counters. ROVER_TLM_ENABLED can disable UDP output.
Earlier development increased patrol cruise from 250 to 300 mm/s and manual PWM limit
from 50% to 85%; these are historical changes, not a statement of current saved settings.
The later UART integration added SP/PK frames, permission checks and a web bypass control.
Packet accounting can count HTTP requests rather than all 802.11 data frames.
Frequent browser polling and manual heartbeats therefore affect stamina accounting.
Compile flags, runtime bypass and saved parameters determine actual operation.
This is an English summary of historical documentation; source files define current behavior.
