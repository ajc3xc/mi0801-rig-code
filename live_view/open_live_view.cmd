@echo off
rem Watch the Pi's thermal live view in this computer's browser, without screen-sharing delay.
rem The live view must be open on the Pi. Close the small "tunnel" window to stop.
start "thermal live view tunnel - close to stop" /min ssh -o HostKeyAlias=<PI_HOST_ALIAS> -o ServerAliveInterval=5 -N -L 8765:<PI_IP>:8765 <PI_USER>@<PI_HOST>
timeout /t 3 /nobreak >nul
start "" http://localhost:8765
