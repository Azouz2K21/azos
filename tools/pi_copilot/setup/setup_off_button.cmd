@echo off
rem One time: lets the panel's off button turn off the Pi. Asks for the Pi's password.
set PI=%1
if "%PI%"=="" set PI=pilot@dronepi.local
scp -q "%~dp0allow_off.sh" %PI%:/tmp/allow_off.sh
ssh -t %PI% "sudo sh /tmp/allow_off.sh"
pause
