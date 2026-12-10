# Pond-monitor

Koi pond water-quality monitor, auto-fill valve and fish feeder for a 500–2000 gal pond.
Arduino Uno R4 WiFi + Grove Base Shield V2, no-solder build, reporting over MQTT to Home Assistant.

Originally inspired by the element14 "Just Encase" design challenge write-up:
https://community.element14.com/challenges-projects/design-challenges/just-encase/b/blog/posts/blog-12---wrap-up-conclusions-next-steps-lessons-and-more

## What it does

- Measures temperature, pH, dissolved oxygen, turbidity, TDS, ammonia and nitrate, plus filter and aerator flow and pond level
- Auto-fills via a 12 V normally-closed solenoid when level drops below 40%, stopping at 80%; latches off with an alert after a 10 min continuous fill or 60 min/day total
- Feeds with an FS90R continuous-rotation servo every 12 h or on an MQTT command
- Wired W5500 Ethernet on 802.3af PoE as the primary link, with automatic WiFi failover

## Layout

| Path | Contents |
|---|---|
| `firmware/pond_monitor_r4/pond_monitor_r4.ino` | Arduino sketch (Ethernet/WiFi, MQTT, sensors, fill valve, feeder) |
| `docs/pond_monitor_r4_BOM.txt` | Bill of materials (Rev 7) with pricing notes |
| `docs/wiring/pond_wiring_shield_v4.svg` | Part 1: shield, W5500, PoE, relay, valve |
| `docs/wiring/pond_wiring_i2c_v4.svg` | Part 2: I2C hub and Atlas EZO carriers |

## Hardware summary

| Item | Pin | Notes |
|---|---|---|
| DFRobot pH SEN0169 / turbidity SEN0189 / TDS SEN0244 | A0 / A1 / A2 | Gravity-to-Grove adapter cables (3-pin Gravity connector) |
| DS18B20 KIT0021 | D4 | |
| DIGITEN G3/4" flow sensors (filter, aerator) | D3, D2 | 330 pulses/L each, Grove male jumper cables; the R4 only has hardware interrupts on D2 and D3 |
| 5V relay module (fill valve) | D5 | Grove male jumper: GND, VCC, D5 sockets |
| Grove Ultrasonic Ranger | D6 | Pond level |
| FS90R servo (feeder) | D9 | Grove male jumper: GND, VCC, D9 sockets; leave D10 socket empty |
| W5500 Ethernet | D10-D13 (SPI), 3.3 V | Six Dupont jumpers |
| Atlas EZO-DO / NH3 / NO3 | I2C 0x61 / 0x70 / 0x68 | ISCCB-2 isolated carriers via Grove I2C hub |

Power: 5 V from a UCTRONICS 802.3af PoE splitter to the R4 USB-C port; 12 V from a separate wall adapter for the solenoid only.

## MQTT

Published: `pond/temperature`, `ph`, `dissolved_oxygen`, `turbidity`, `tds`, `ammonia`, `nitrate`, `flow_filter`, `flow_aerator`, `level_pct`, `fill_valve`, `fill_enabled`, `fill_daily_secs`, `fill_alert`, `feeder_last_ok`, `feeder_enabled`, `status`, `transport`

Commands: `pond/feed`, `pond/feeder_enable`, `pond/fill_enable`, `pond/fill_open`, `pond/fill_close`

**Home Assistant:** the sketch publishes MQTT auto-discovery on every connect, so a "Pond Monitor" device appears automatically with all sensors, the valve state, switches (auto-fill, auto-feeder) and buttons (feed now, open/close valve). Availability uses `pond/status` (`online`/`offline` via last-will). Requires the MQTT integration with discovery enabled (the default, prefix `homeassistant`). If you previously added these entities by hand in YAML, remove them to avoid duplicates.

## Libraries

Ethernet, WiFiS3, Servo (built in); PubSubClient (Nick O'Leary); DallasTemperature; OneWire.

## Setup and calibration

1. Copy `firmware/pond_monitor_r4/secrets.h.example` to `secrets.h` in the same folder and fill in your WiFi and MQTT details (`secrets.h` is git-ignored, so your credentials are never committed).
   The board uses a static IP (192.168.1.63/24, gateway and DNS 192.168.1.254) on both Ethernet and WiFi, so keep that address reserved or outside your DHCP pool. Override it in `secrets.h` if needed.
2. Set `LEVEL_EMPTY_CM` / `LEVEL_FULL_CM` after mounting the ultrasonic sensor, then tune `FILL_LOW_THRESHOLD` / `FILL_HIGH_THRESHOLD`.
3. pH: two-point calibration with pH 4.00 and 7.00 buffers; adjust `PH_MIDPOINT_V`.
4. DO: atmospheric calibration with the EZO `Cal` command.
5. Feeder: if food is pushed the wrong way, set `SERVO_FEED_ANGLE` to 180; tune `SERVO_FEED_MS` for portion size.
6. Confirm the filter and aerator pipes are G3/4" BSP before ordering the flow sensors.

EZO-NH3 and EZO-NO3 circuits are often out of stock; order directly from atlas-scientific.com.
