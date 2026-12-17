# STM32F4 2 kW Smart Power Outlet

A 2 kW mains-power outlet with local touch control, live electrical measurements, Wi-Fi control, and STM32 firmware-over-the-air (FOTA) updates.

> **Safety warning:** This project contains 220/230 VAC mains circuitry and no isolation between mains and measurement components. Assembly and testing require appropriate mains-safety practices and should be performed only by a qualified person. Never touch exposed conductors or modify the PCB while energised.

## Features

- Voltage, current, active power, apparent power, and power factor measurement with an HLW8032
- 320 x 240 ILI9341 TFT display with XPT2046 resistive touch input
- Touch-monitor, SSR control, countdown timer, and setup pages
- STM32F401CCU6 application firmware and separate FOTA bootloader
- ESP8266 Wi-Fi HTTP API for telemetry, relay control, and firmware updates
- Python Tkinter dashboard for telemetry, relay control, and FOTA
- Persistent touch calibration and screen settings in STM32 flash
- STM32F401CCU6 220 VAC power-meter PCB design and manufacturing files

## Repository layout

| Path | Description |
| --- | --- |
| `Src_STM32/2kW_SmartOutlet/` | STM32CubeMX/CMake application firmware |
| `FOTA/F401CCU6_Bootloader/` | STM32F401CCU6 serial firmware bootloader |
| `FOTA/ESP8266_SLAVE/ESP8266_SLAVE.ino` | ESP8266 Wi-Fi bridge, HTTP API, and FOTA client |
| `FOTA/flashmote/` | Tkinter desktop controller and HTTP firmware server |
| `FOTA/testFlash/` | Firmware binary examples |
| `220VAC_PowerMeter/` | KiCad schematic, PCB, PDF, and Gerber manufacturing data |

## Hardware

- STM32F401CCU6 application processor
- HLW8032 energy-monitoring sensor
- ILI9341 320 x 240 TFT display
- XPT2046 resistive touch controller
- SSR output controlled through the main output switch
- ESP8266 wireless bridge
- STM32F401CCU6 220 VAC power-meter board

The KiCad project is `220VAC_PowerMeter/220VAC_PowerMeter.kicad_pro`. Ready-to-manufacture Gerbers are in `220VAC_PowerMeter/GERBER/`, and `220VAC_PowerMeter/220VAC_PowerMeter.pdf` is a printable board reference.

## Building the STM32 application

The application project is in `Src_STM32/2kW_SmartOutlet/` and uses CMake presets with the ARM/Clang toolchain:

```sh
cd Src_STM32/2kW_SmartOutlet
cmake --preset Debug
cmake --build --preset Debug
```

The post-build step creates both `.hex` and `.bin` firmware files. The application is linked to start at `0x08008000`, leaving room for the bootloader and reserved flash regions.

## Building the bootloader

```sh
cd FOTA/F401CCU6_Bootloader
cmake --preset Debug
cmake --build --preset Debug
```

Flash the bootloader build to the beginning of STM32 flash first, then flash or update the application binary at `0x08008000`.

## ESP8266 setup

Open `FOTA/ESP8266_SLAVE/ESP8266_SLAVE.ino` in the Arduino IDE or Arduino CLI. Install the ESP8266 board package and enable the appropriate filesystem support for LittleFS.

Before uploading, review and set:

- Wi-Fi SSID and password
- Default firmware download URL
- STM32/ESP8266 serial wiring

The firmware uses ESP8266 serial swap mode: ESP8266 D8/GPIO15 connects to the STM32 RX line and D7/GPIO13 connects to the STM32 TX line.

## Desktop controller

Install the optional serial library and start the controller:

```sh
python -m pip install pyserial
python FOTA/flashmote/flashmote.py
```

The controller can start a local HTTP server for firmware binaries, monitor the outlet over Wi-Fi or serial, control the relay, and trigger FOTA.

Edit `FOTA/flashmote/smart_outlet_config.json` for machine-specific IP addresses, serial ports, endpoints, and firmware paths. Do not commit machine-specific credentials or absolute paths.

## HTTP API

The ESP8266 exposes:

| Endpoint | Purpose |
| --- | --- |
| `GET /api/status` | JSON telemetry, relay state, STM32 availability, and FOTA status |
| `GET /api/relay?cmd=on` | Turn the outlet on |
| `GET /api/relay?cmd=off` | Turn the outlet off |
| `GET /api/relay?cmd=toggle` | Toggle the outlet |
| `GET /api/ota?url=<firmware-url>` | Download and flash an STM32 firmware binary |

FOTA requests lock the ESP8266 API until flashing completes or fails.

## STM32 serial commands

The ESP8266 and STM32 exchange text telemetry/control commands at 115200 baud, including:

- `GET_DATA`
- `RELAY_ON`
- `RELAY_OFF`
- `RELAY_TOGGLE`
- `OTA_READY`

Firmware OTA packets use CRC16 and acknowledgement framing handled by the bootloader and ESP8266 implementation.
