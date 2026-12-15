# S3 UART integration

WROOM GPIO17 TX -> S3 GPIO39 RX; S3 GPIO42 TX -> WROOM GPIO16 RX; common GND.
Do not connect the boards' regulated 3V3 outputs together. UART: 115200, 8N1.
Frames are newline-delimited with XOR checksums; linkframe.h implements framing.
SP frames carry stamina and permission from S3. PK frames report drive state and packet counts.
VV frames carry both Vive receivers and validity bits. AR/AC/AX/AK implement remote sessions.
A single serial reader dispatches frames; do not create competing readers on the same port.
S3LINK_ENFORCE and runtime bypass affect permission enforcement; no flags were changed
in this English translation. Inspect the actual build configuration before operation.
The root README documents the current sketch pair. This replaces legacy integration prose.
