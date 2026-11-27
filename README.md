# ESP8266 GPIO Outputs

This project configures the ESP8266 NodeMCU pins D0-D8 as digital outputs. The device connects to WiFi and can receive output commands over MQTT.

## Features

- **WiFi Connectivity:** Uses [WiFiManager](https://github.com/tzapu/WiFiManager) to automatically create a hotspot if WiFi credentials are missing or invalid. Credentials are entered via a captive portal and stored on the ESP—no need to hardcode them.
- **MQTT Integration:** Controls each GPIO output with MQTT commands. MQTT authentication is supported if configured.
- **GPIO Outputs:** D0-D8 can be controlled individually using MQTT commands.
- **OTA Updates:** Supports over-the-air firmware updates via ArduinoOTA.
- **Logging:** Uses EspMultiLogger for structured logging and debugging.

## Usage

1. **WiFi Setup:**  
   On first boot or if WiFi credentials are missing, the ESP creates a hotspot (default: `ESP_AccessPoint`).  
   Connect to this WiFi with your phone or PC, open [http://192.168.4.1](http://192.168.4.1), and enter your WiFi credentials.  
   The ESP will store these and connect automatically on future boots.

2. **Configure MQTT:**  
   Set your MQTT server address, port, and (optionally) authentication in `main.cpp`.

3. **Test GPIO LEDs:**
   At startup, the firmware runs the `chase` pattern across D0-D8; connect each LED with a series resistor. Select patterns by publishing to `<device_prefix>/gpio/pattern/set`: `chase`, `alternate`, `wave`, `twinkle`, `twinkle_fast`, or `off`. `twinkle_fast` updates on every main-loop iteration and suppresses per-pin debug output for speed. A command to an individual GPIO topic stops the animation and switches to manual control. D3, D4, and D8 are boot-strap pins; attached circuits must not force the wrong logic level during reset.

4. **Control GPIOs via MQTT:**
   Publish to `<device_prefix>/gpio/D<n>/set`, where `<n>` is 0 through 8. Payloads `ON`/`1` switch the output high; `OFF`/`0` switch it low. For example: `ESP_Default/gpio/D0/set` with payload `ON`.

   Set global LED brightness by publishing an integer from `0` to `100` to `<device_prefix>/gpio/brightness/set`. `0` is off and `100` is full brightness; PWM dimming also applies to active patterns.

5. **Build & Upload:**
   Use PlatformIO to build and upload the firmware to your ESP8266 device.

6. **Monitor:**
   Health and connectivity information remains available on the configured MQTT health topics.

## Improvements

- WiFi credentials are now managed via a captive portal using WiFiManager, making setup easier and more secure.
- GPIO output commands are received individually over MQTT.
- OTA and structured logging are integrated for easier maintenance and debugging.

## Todo

### MQTT integration

- [x] General usage
- [x] Usage of authentication
- [ ] Usage of encryption

### General stuff

- [ ] version automation
- [ ] check if firmware from github could be flashed directly so that releases make sense
- [ ] testing :D
