# Edge Node — Measure & TX

Frozen firmware build for the **Heltec WiFi LoRa 32 V3** (ESP32-S3 + SX1262) edge node. Reads soil moisture, soil temperature, air temperature/humidity, and battery voltage, then transmits a 16-byte binary LoRa packet on a TDMA schedule.

Part of the [IoT Soil & Ambient Monitoring System](https://github.com/ounguder/iot-system-et).

## What This Firmware Does

1. **Boot** — connects to WiFi, syncs time via NTP
2. **Measure** — reads 4 sensors every TX slot
3. **Encode** — packs readings into a 16-byte binary frame (protocol v1, little-endian)
4. **Transmit** — sends 3-packet LoRa burst (SEQ 0/1/2) in the node's TDMA window
5. **Sleep** — waits for the next scheduled slot

## Sensors

| Sensor | Model | Interface | Measurement |
|--------|-------|-----------|-------------|
| Soil Moisture | SEN0308 (capacitive) | ADC, GPIO7 | 0–100 % (gravimetric) |
| Soil Temperature | DS18B20 | OneWire, GPIO4 | -55.0–125.0 °C |
| Air Temp + Humidity | SEN0385 (SHT30) | I2C @0x44 | -40–85 °C / 0–100 %RH |
| Battery Voltage | Resistive divider | ADC, GPIO2 | 0.00–20.00 V |

## LoRa Configuration

| Parameter | Value |
|-----------|-------|
| Frequency | 868.1 MHz |
| Spreading Factor | SF12 |
| Bandwidth | 125 kHz |
| Coding Rate | 4/5 |
| TX Power | 14 dBm |
| Preamble | 8 symbols |
| CRC | On |
| Sync Word | 0x12 (private) |
| Payload | 16 bytes |

## Binary Frame v1 (16 bytes, little-endian)

```
Offset  Width  Field     Type          Scale   Range
0x00    1      VER       uint8         —       1
0x01    1      NODE      uint8         —       1..255
0x02    1      SEQ       uint8         —       0..2
0x03    4      TIME      uint32 LE     —       epoch >= 1700000000
0x07    1      SM_PCT    uint8         —       0..100 %
0x08    2      ST_C      int16 LE      /10     -55.0..125.0 °C
0x0A    2      AT_C      int16 LE      /10     -40.0..85.0 °C
0x0C    2      AH_PCT    uint16 LE     /10     0.0..100.0 %RH
0x0E    2      VB_V      uint16 LE     /100    0.00..20.00 V
```

## Repository Structure

```
├── README.md               This file
├── FIRMWARE.md              Detailed firmware documentation (v1.0.0)
├── src/
│   ├── main.cpp             All firmware logic (single-file)
│   ├── platformio.ini       PlatformIO build configuration
│   ├── node_config.h.example  Config template (optional override)
│   └── edge-node.ino        Arduino IDE entry point
├── bin/
│   └── firmware_node1.bin   Pre-compiled binary (Node 1, DEPLOY_MODE 0)
└── proof/
    └── *.png                Proof-of-operation screenshots
```

## Quick Start

### Option A: Flash the pre-built binary

Use [esptool](https://docs.espressif.com/projects/esptool/en/latest/) or the PlatformIO upload target:

```bash
esptool.py --chip esp32s3 --port COMx write_flash 0x0 bin/firmware_node1.bin
```

### Option B: Build from source

**Prerequisites:**
- [PlatformIO CLI](https://platformio.org/install/cli)
- Heltec_ESP32_Dev-Boards v2.1.5, OneWire, DallasTemperature libraries
- A `secrets.h` file in `src/` with your WiFi credentials:

```c
#pragma once
#define WIFI_SSID "your_ssid"
#define WIFI_PASS "your_password"
```

**Build and flash:**

```bash
# Copy source to a PlatformIO project
mkdir -p my_build/src
cp src/main.cpp src/platformio.ini src/edge-node.ino my_build/
mv my_build/platformio.ini my_build/
cp src/main.cpp my_build/src/
# Create secrets.h
echo '#pragma once' > my_build/src/secrets.h
echo '#define WIFI_SSID "your_ssid"' >> my_build/src/secrets.h
echo '#define WIFI_PASS "your_pass"' >> my_build/src/secrets.h

cd my_build
python -m platformio run -e node1           # compile
python -m platformio run -e node1 -t upload # flash
python -m platformio device monitor -e node1 # monitor (115200 baud)
```

### Changing Node ID

Build with a different environment:

```bash
python -m platformio run -e node2   # NODE_ID=2
python -m platformio run -e node3   # NODE_ID=3
```

## Operating Modes

| Mode | DEPLOY_MODE | Scheduling | WiFi |
|------|------------|------------|------|
| **Test/Demo** | 0 (default) | 10-min TDMA: Node1 at min 1,5 / Node2 at min 2,6 / Node3 at min 3,7 | On (NTP resync every 24h) |
| **Field** | 1 | 8-hour intervals, 2-min node stagger | One-shot NTP then off |

## Expected Serial Output

```
System alive, Node ID = 1
WiFi OK, IP=192.168.1.100
NTP OK, epoch=1740700000
LoRa init OK
SEN0385 OK @0x44
DFR0198 OK
UTC 14:31:05 next_slot=35
TX [BIN v1] NODE=1 SEQ=0 TIME=1740700000 SM=42% ST=18.5C AT=22.3C AH=55.2% VB=3.72V
```

## Companion: Gateway LoRa Receiver

This edge node transmits to a **Nucleo-L476RG + LR1121** gateway receiver.
See [gateway_lora_rx_only](https://github.com/ounguder/gateway_lora_rx_only) for the gateway firmware.

## Version

**v1.0.0** — 2026-02-27

See [FIRMWARE.md](FIRMWARE.md) for full technical documentation including calibration constants, sensor details, and known issues.

## License

This is a frozen firmware snapshot for academic/demonstration purposes.
