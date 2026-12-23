# ESP32 GPIO Outputs

This project configures fifteen logical outputs (D0-D14) on a NodeMCU-32S ESP32. The device connects to WiFi and receives output commands over MQTT.

## Features

- **WiFi Connectivity:** Uses [WiFiManager](https://github.com/tzapu/WiFiManager) to automatically create a hotspot if WiFi credentials are missing or invalid. Credentials are entered via a captive portal and stored on the ESP—no need to hardcode them. If Wi-Fi disconnects during operation, the firmware requests a reconnect immediately and retries every five seconds until the connection returns.
- **MQTT Integration:** Controls each GPIO output with MQTT commands. MQTT authentication is supported if configured.
- **WLED Audio Sync:** In the selected `audio_sync` or `audio_sync_all` pattern, receives WLED Audio Reactive UDP sync on multicast `239.0.0.1:11988`. Audio volume controls chase brightness and speed in `audio_sync`, or the brightness of all continuously lit LEDs in `audio_sync_all`. Both WLED sync packet versions (v1 and v2) are accepted.
- **GPIO Outputs:** D0-D14 can be controlled individually using MQTT commands.
- **OTA Updates:** Supports over-the-air firmware updates via ArduinoOTA. MQTT and other normal loop work are paused during an update so reconnect attempts cannot interrupt OTA reception; MQTT resumes after a failed update or the device reboot.
- **Logging:** Uses EspMultiLogger for structured logging and debugging.
- **Loop Watchdog:** Restarts the ESP if the main loop does not complete an iteration for five minutes.
- **MQTT Watchdog:** Restarts the ESP after ten minutes of continuous MQTT disconnection, regardless of Wi-Fi status. The reboot guard still limits watchdog restarts.
- **Reboot Guard:** A watchdog can restart the ESP only three times within thirty minutes; further watchdog restarts are blocked until the window expires or the ESP loses RTC memory on a full power cycle.

## Usage

1. **WiFi Setup:**  
   On first boot or if WiFi credentials are missing, the ESP creates a hotspot (default: `ESP_AccessPoint`).  
   Connect to this WiFi with your phone or PC, open [http://192.168.4.1](http://192.168.4.1), and enter your WiFi credentials.  
   The ESP will store these and connect automatically on future boots.

2. **Configure MQTT:**  
   Set your MQTT server address, port, and (optionally) authentication in `main.cpp`.

3. **Test GPIO LEDs:**
   At startup, the firmware runs the `chase` pattern across logical outputs D0-D14; connect each LED with a series resistor. On this NodeMCU-32S, the sketch maps them in order to GPIO4, 13, 14, 16, 17, 18, 19, 21, 22, 23, 25, 26, 27, 32, and 33. UART0 pins, boot-strapping pins, flash pins, and input-only pins are excluded to keep upload and boot reliable. Select patterns by publishing to `<device_prefix>/gpio/pattern/set`: `chase`, `alternate`, `wave`, `twinkle`, `twinkle_fast`, `audio_sync`, `audio_sync_all`, `on`, `off`, or `individual`. In `individual` mode, each output is controlled independently by its `<device_prefix>/gpio/D<n>/set` topic. The shared topic `MyLED/gpio/pattern` accepts the same patterns and controls every subscribed device; publishing `local` there restores that device's last local pattern. Commands received on either topic replace the active pattern; the local `<device_prefix>/gpio/pattern/set` topic is not rewritten by global commands. `on` switches all LEDs on, and `twinkle_fast` updates on every main-loop iteration and suppresses per-pin debug output for speed. The onboard LED on CH340 boards (GPIO2) lights while the WiFi configuration hotspot is active.

4. **Control GPIOs via MQTT:**
   Publish to `<device_prefix>/gpio/D<n>/set`, where `<n>` is 0 through 14. Payloads `ON`/`1` switch the output high; `OFF`/`0` switch it low. For example: `ESP_Default/gpio/D0/set` with payload `ON`.

   Set global LED brightness by publishing an integer from `0` to `100` to `<device_prefix>/gpio/brightness/set`. `0` is off and `100` is full brightness; PWM dimming applies to the external LEDs and the onboard LED on GPIO2. In active patterns, the brightness is retained by each LED state change.

   Set an individual output's brightness by publishing an integer from `0` to `100` to `<device_prefix>/gpio/D<n>/brightness/set`, where `<n>` is 0 through 14. For example, publish `35` to `ESP_Default/gpio/D2/brightness/set` to set D2 to 35%. This changes only that output and takes effect immediately if it is on. The global brightness topic sets all output levels at once; per-output levels are runtime-only and reset to 100% after restart.

   Select `audio_sync` or `audio_sync_all` through the pattern topic to enable WLED Audio Reactive input on multicast `239.0.0.1:11988`; packets are discarded in all other modes. In `audio_sync`, the smoothed audio level controls chase brightness and interval, and audio peaks advance the chase. In `audio_sync_all`, all GPIO LEDs stay on and only their brightness follows the audio level. If packets stop for 2.5 seconds, the device returns to the normal chase pattern.

5. **Build & Upload:**
   Use PlatformIO to build and upload the firmware to the NodeMCU-32S connected on COM5.

6. **Monitor:**
   Health and connectivity information remains available on MQTT topics under `<device_prefix>/health/`. Heap metrics include current free heap (`heap`), minimum free heap since boot (`min_heap`), and largest currently allocatable heap block (`max_alloc_heap`). Runtime metrics include loop iterations per second, average loop duration, and maximum loop duration in microseconds (`loop_iterations_per_second`, `loop_average_duration_us`, and `loop_max_duration_us`). These new metrics are published about once per minute and retained. The Home Assistant health entity becomes unavailable if no health status update is received for five minutes; if the MQTT client disconnects unexpectedly, the MQTT Last Will publishes `offline` to `<device_prefix>/availability`.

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
