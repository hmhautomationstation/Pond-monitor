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

## Web page

Once the board has an IP it serves a page on port 80 (e.g. `http://192.168.1.63/`) over whichever link is active, Ethernet or WiFi. It shows all readings, feeder and fill-valve state, and the last 10 feeds. You can feed now, jog the servo forward or reverse, turn auto-feed and auto-fill on or off, open or close the valve, and change feed interval, servo run time and fill start/stop levels. Those settings are saved in flash and survive a reboot.

There is **no password** (same as the cat feeder), so keep it on your LAN and don't port-forward it. The JSON API is `/api/status`, `/api/feed`, `/api/jog?dir=1&ms=500`, `/api/feeder?enable=1`, `/api/fill?cmd=open|close|enable|disable` and `/api/set?feed_hours=&feed_ms=&fill_low=&fill_high=`. The page itself is `firmware/pond_monitor_r4/web_page.h`.

## Servo auger drive (hardware/printables)

The original auger had no servo connection, so these parts adapt it to the FS90R using the same drive train as the cat feeder (servo horn, coupler, hex stub). The original STLs are untouched. `hardware/scripts/make_servo_drive.py` regenerates the new ones (needs `trimesh`, `manifold3d`, `numpy`).

| File | What it is |
|---|---|
| `Auger_servo.stl` | Original auger plus a 10 mm across-flats hex stub, 10.5 mm long, with a 45 degree support cone |
| `Servo_coupler.stl` | Hex bore 10.4 mm AF on the auger stub; two crossed 7.5 mm slots for the servo horn (2-arm or cross horn); no magnets |
| `tampa_da_tampa_servo.stl` | Original cover plate with a 19.6 mm centre hole for the stub |

Print notes: PETG. Print the auger standing on the hex stub with a brim and slow outer walls (as for the cat feeder), and the coupler horn-face down. The parts are checked for no overlap in a computed assembly, but the original files have no assembly positions, so a test fit is needed. **No servo mount is included.** The old `Motor_bracket.stl` is for a DC motor and does not suit the FS90R.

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
