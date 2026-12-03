# MI0801 thermal rig: firmware and Raspberry Pi scripts

Code for the thermal characterization rig described in the MI0801 study:

- `esp32_firmware/`: the PT100 readout node (MAX31865 board, ESP32) firmware.
- `pi_network/`: the Wi-Fi rejoin script, with its systemd service and timer, for the Raspberry Pi.
- `live_view/pi/`: a udev rule that restores the ESP32 USB serial port.
- `heater_tests/`: bench scripts for the heater A/B test and the sensor check, with a short README.

No recordings, logs or calibration data are in this repository.

No licence is granted yet. Please ask before reusing this code.
