# MI0801 thermal rig: firmware, dashboard and Raspberry Pi scripts

Research code for the thermal characterization rig described in the MI0801 study:

- `esp32_firmware/`: the PT100 readout node firmware (MAX31865 board, ESP32).
- `live_view/thermal_live.py`: the live thermal dashboard that runs on the Raspberry Pi and is viewed in a browser.
- `live_view/open_live_view.cmd`: a Windows helper that opens an SSH tunnel to the dashboard. Host, user and address are replaced with placeholders; set them for your own network.
- `live_view/pi/`: a udev rule that restores the ESP32 USB serial port.
- `pi_network/`: the Wi-Fi rejoin script, with its systemd service and timer, for the Raspberry Pi.
- `heater_tests/`: bench scripts for the heater A/B test and the sensor check, with a short README.

No recordings, logs or calibration data are in this repository.

No licence is granted yet. Please ask before reusing this code.
