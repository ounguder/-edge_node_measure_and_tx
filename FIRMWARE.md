# Edge Node — Measure & TX

**Version:** v1.0.0
**Date:** 2026-02-27
**Status:** Running
**Target:** Heltec WiFi LoRa 32 V3 (ESP32-S3 + SX1262)

---

## Purpose

Standalone edge node firmware for soil and ambient monitoring. Reads four sensors, encodes a 16-byte binary frame v1 packet, and transmits via LoRa on a TDMA schedule. WiFi is used only for NTP time synchronisation.

- Supports 3 independently-addressed nodes (NODE_ID 1/2/3)
- Two operating modes: DEPLOY_MODE 0 (test/demo) and DEPLOY_MODE 1 (field)
- Per-node calibration constants for battery voltage and soil moisture
- Optional `node_config.h` override via web-based configurator

---

## LoRa Parameters

| Parameter        | Value                | Notes                                      |
|------------------|----------------------|----------------------------------------------|
| Frequency        | 868 100 000 Hz       | Nominal (measured physical emission: 868 094 500 Hz, SX1262 crystal offset -5500 Hz) |
| Spreading Factor | SF12                 | Maximum range, lowest data rate             |
| Bandwidth        | 125 kHz              | BW index 0 in RadioLib/Heltec API           |
| Coding Rate      | 4/5                  | CR index 1 in RadioLib/Heltec API           |
| Preamble         | 8 symbols            |                                              |
| Header Mode      | Explicit             | `fixLen = false`                             |
| CRC              | On                   |                                              |
| IQ               | Standard             | No inversion                                 |
| Sync Word        | 0x12                 | Private network                              |
| Payload Length   | 16 bytes             | Binary frame v1 (FSD §6.1)                  |
| TX Power         | 14 dBm               |                                              |
| TX Timeout       | 3000 ms              | Radio.SetTxConfig timeout                    |

---

## Frame Structure — Binary Frame v1 (16 bytes, little-endian)

| Offset | Width | Field    | Wire Type     | Scale | Physical Range        |
|--------|-------|----------|---------------|-------|-----------------------|
| 0x00   | 1     | VER      | uint8_t       | —     | 1 (current)           |
| 0x01   | 1     | NODE     | uint8_t       | —     | 1..255                |
| 0x02   | 1     | SEQ      | uint8_t       | —     | 0..2                  |
| 0x03   | 4     | TIME     | uint32_t LE   | —     | epoch >= 1700000000   |
| 0x07   | 1     | SM_PCT   | uint8_t       | —     | 0..100 %              |
| 0x08   | 2     | ST_C     | int16_t LE    | /10   | -55.0..125.0 C        |
| 0x0A   | 2     | AT_C     | int16_t LE    | /10   | -40.0..85.0 C         |
| 0x0C   | 2     | AH_PCT   | uint16_t LE   | /10   | 0.0..100.0 %RH        |
| 0x0E   | 2     | VB_V     | uint16_t LE   | /100  | 0.00..20.00 V         |

**Encoding:** `memcpy()` for all multi-byte fields (native little-endian on ESP32). Signed fields use standard two's complement. Scale applied before cast (e.g., `int16_t st_raw = (int16_t)(st_c * 10.0f)`).

---

## Sensors

| Sensor       | Model    | Interface    | Pin(s)      | Measurement            | Error Flag |
|--------------|----------|-------------|-------------|------------------------|------------|
| Soil Moisture| SEN0308  | Analog (ADC)| GPIO7       | 0..100 % (gravimetric) | —          |
| Soil Temp    | DS18B20  | OneWire     | GPIO4       | -55.0..125.0 C         | kErrSoilTemp (0x02) |
| Air Temp/Hum | SEN0385  | I2C @0x44   | SDA=41, SCL=42 | -40.0..85.0 C / 0..100 %RH | kErrAmbient (0x01) |
| Battery      | Resistive divider | Analog (ADC) | GPIO2 | 0.00..20.00 V        | —          |

### Sensor Power

- GPIO47 controls sensor power rail (active LOW)
- 500 ms warmup delay after power-on before first read
- Power enabled at boot, stays on continuously

### ADC Configuration

- Resolution: 12-bit (0..4095)
- Attenuation: 11 dB (full 3.3V range)
- Averaging: 32 samples with 4 discard samples per channel
- 250 us delay between samples for settling

### Soil Moisture Calibration

Gravimetric moisture content derived from capacitive sensor voltage:

```
GMC% = kSmGmcIntercept + (kSmGmcSlope * V_sensor)
```

Default: intercept = 114.608, slope = -43.252. Result clamped to 0..100%, then per-node fine trim applied.

### Battery Voltage Calibration

Two-point calibration from known input:

```
V_battery = (ADC_counts / 4095) * V_ref * (V_cal_input / V_cal_adc) * fine_trim
```

Default: V_ref = 3.3V, V_cal_input = 12.00V, V_cal_adc = 2.080V.

---

## Per-Node Calibration Defaults

| Constant         | Node 1   | Node 2   | Node 3   |
|------------------|----------|----------|----------|
| CFG_VBAT_FINE_TRIM | 1.0431 | 1.0508   | 1.0067   |
| CFG_SM_FINE_TRIM   | 0.9941 | 0.9969   | 0.9818   |

These defaults are compiled in via `#ifndef` guards. The web configurator can override them via `node_config.h`.

---

## Operating Modes

### DEPLOY_MODE 0 (Test / Demo)

- WiFi connects at boot for NTP time sync
- NTP resync every 24 hours (86 400 000 ms)
- NTP retry every 5 minutes if initial sync fails
- **TDMA schedule:** 10-minute frame, each node gets two 10-second TX windows per frame

| Node | TX Minutes (mod 10) |
|------|---------------------|
| 1    | min 1, min 5        |
| 2    | min 2, min 6        |
| 3    | min 3, min 7        |

- TX window: first 10 seconds of the assigned minute
- 3-packet burst per window (SEQ 0, 1, 2) with >= 1200 ms gap between packets
- No TX until NTP time is valid

### DEPLOY_MODE 1 (Field)

- One-shot NTP sync at boot, then WiFi off permanently
- Fallback: serial command `SET TIME=<epoch>` via `settimeofday()`
- **TX interval:** every 8 hours (28 800 s), aligned to UTC epoch boundaries
- **Node stagger:** 2 minutes (120 s) between nodes (Node1 at +0s, Node2 at +120s, Node3 at +240s)
- 3-packet burst per TX event with >= 1200 ms gap
- If time not valid: fallback to fixed interval from boot

---

## Serial Output (Debug UART)

- **Interface:** USB CDC (ESP32-S3 native USB)
- **Baud:** 115 200
- **Format:** 8-N-1

### Boot Sequence (expected, DEPLOY_MODE 0)

```
System alive, Node ID = 1
WiFi OK, IP=192.168.x.x
NTP OK, epoch=1740700000
LoRa init: Mcu.begin...
LoRa init: Radio.Init...
LoRa init: Radio.SetChannel...
LoRa init: Radio.SetTxConfig...
LoRa init OK
SEN0385 OK @0x44
DFR0198 OK
```

### Periodic Debug (every 2s)

```
UTC 14:31:05 next_slot=35
```

### Measurement Log (every 10s)

```
MEAS (10s update):
SM_RAW=2145 counts, SM_V=1.72 V, SM_PCT=42 %
ST_C=18.50 C
AT_C=22.30 C, AH_PCT=55.20 %RH
VB_RAW=2585 counts, VB_V=3.72 V
```

### On TX (expected)

```
TX [BIN v1] NODE=1 SEQ=0 TIME=1740700000 SM=42% ST=18.5C AT=22.3C AH=55.2% VB=3.72V
TX [BIN v1] NODE=1 SEQ=1 TIME=1740700001 SM=42% ST=18.5C AT=22.3C AH=55.2% VB=3.72V
TX [BIN v1] NODE=1 SEQ=2 TIME=1740700002 SM=42% ST=18.5C AT=22.3C AH=55.2% VB=3.72V
```

---

## Build System

- **Platform:** PlatformIO with pioarduino (Arduino-ESP32 core 3.x / IDF 5.x)
- **Board:** heltec_wifi_lora_32_V3
- **Framework:** Arduino
- **Libraries:** Heltec_ESP32_Dev-Boards v2.1.5, OneWire, DallasTemperature (from Arduino libraries dir)
- **Precompiled lib:** `liblorawan.a` (ESP32-S3 variant, linked via `-L`/`-l` flags)

### Build Commands

```bash
cd edge-node

# Compile node 1 (default)
python -m platformio run -e node1

# Compile specific node
python -m platformio run -e node2

# Flash
python -m platformio run -e node1 -t upload

# Serial monitor
python -m platformio device monitor -e node1

# Compile all nodes
python -m platformio run
```

### Build Flags (per-node)

| Flag | Node 1 | Node 2 | Node 3 |
|------|--------|--------|--------|
| NODE_ID | 1 | 2 | 3 |
| DEPLOY_MODE | 0 | 0 | 0 |
| upload_port | COM1 | COM2 | COM3 |

Common flags: `-DHELTEC_BOARD=30`, `-DRADIO_CHIP_SX1262`, `-DREGION_EU868`, `-DDEPLOY_MODE=0`

---

## Files

| Path | Description |
|------|-------------|
| `src/main.cpp` | All firmware logic (sensors, LoRa TX, NTP, TDMA, binary frame encoding) |
| `src/platformio.ini` | PlatformIO build configuration (3 node environments) |
| `src/node_config.h.example` | Reference template for configurator-generated config header |
| `src/edge-node.ino` | Arduino IDE entry point (delegates to app_setup/app_loop) |
| `bin/firmware_node1.bin` | Compiled binary for Node 1, DEPLOY_MODE 0 |
| `proof/` | Proof of operation (photos/screenshots) |

### Dependencies (not included — install via PlatformIO)

- Heltec_ESP32_Dev-Boards v2.1.5
- OneWire library
- DallasTemperature library
- pioarduino ESP32 platform (53.03.13)

---

## Known Issues

| Issue | Impact | Mitigation |
|-------|--------|------------|
| SX1262 crystal offset -5500 Hz | TX centre freq is 868 094 500 Hz, not nominal 868.1 MHz | Gateway tuned to measured frequency |
| Only Node 1 binary included | Node 2/3 not pre-built | Build with `python -m platformio run -e node2` etc. |
| WiFi credentials in secrets.h | Cannot build without user's secrets.h | Create secrets.h with `WIFI_SSID` and `WIFI_PASS` defines |
| SEN0385 occasional CRC mismatch | Warning printed, raw sample still used | Sensor data path stays alive; false readings are rare |
| DS18B20 retry at boot | May miss sensor if slow to power up | 3 retries with 250 ms delay |

---

## Proof of Operation

> Photo to be provided — place in `proof/` directory.

---

## Version History

| Version | Date       | Changes |
|---------|------------|---------|
| v1.0.0  | 2026-02-27 | Initial frozen build. Binary frame v1, 4 sensors, TDMA scheduling, DEPLOY_MODE 0/1 support. |
