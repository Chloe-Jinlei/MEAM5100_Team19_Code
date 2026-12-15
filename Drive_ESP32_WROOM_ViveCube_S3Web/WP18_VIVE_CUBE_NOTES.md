# Cube remote-session integration - historical notes

cube_remote.h permits S3-controlled wheel targets over the same UART used by Vive and stamina.
AR,token starts a session; AC,token,seq,left+1000,right+1000 commands wheel speeds;
AX,token cancels; AK returns token, sequence, status and stopped confirmation.
The receiver checks session tokens, command freshness and sequence order.
SP frames refresh permission. A single UART reader routes each frame type.
Manual takeover, Stop and competing autonomous modes cancel the session.
The original integration used tighter speed/PWM limits than later versions;
consult cube_remote.h and the main sketch for the actual limits and obstacle behavior.
The root package README identifies the correct S3 sketch; legacy sketch names are obsolete.
Historical protocol tests exercised timeout, replay rejection, cancellation and handshake.
Those historic results are not a new hardware validation of this English package.
