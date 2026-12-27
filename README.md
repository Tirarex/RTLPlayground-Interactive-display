# RTLPlayground CYD monitor

A small touchscreen status display for the cheap 2.5G switches running
[RTLPlayground](https://github.com/RTLPlayground/firmware)
(originally [logicog/RTLPlayground](https://github.com/logicog/RTLPlayground)) - the
Realtek RTL8372/RTL8373 boxes sold under Goodtop, keepLINK, Horaco and friends.

It gives the switch what a MikroTik or Ubiquiti edge device already has: a live page with
per-port link state, speed, traffic, errors and SFP optics, always on next to the box.
There is no web server and no extra software on a PC - an ESP32-2432S028 touch display
(CYD, 320x240) hangs off the switch's **serial console port** and renders what the CLI
answers.

The display only asks questions. Every command it sends is a read-only query, nothing here
changes the switch configuration, and it can be unplugged at any moment.

UniFi data (controller, adopt state, uplink, informs) comes from the
[Perkka2/goodtop-unifi](https://github.com/Perkka2/goodtop-unifi) fork of RTLPlayground,
which adds a UniFi agent to these switches. On firmware without that agent the UniFi rows
are simply not shown.

## Photo

![CYD beside the switch](photo.jpg)

## Screens

Five icons along the bottom; the port strip on top is present everywhere, and tapping a
port opens its card.

| Screen | Contents |
|---|---|
| Home | total TX/RX pps, total errors, traffic graph over all ports, hostname, IP, ASIC temperature, UniFi agent state |
| Ports | one port: TX/RX pps, history graph, learned MACs, error counter, VLAN, negotiated master/slave and pause, port name. Optical ports instead show the module: type, EEPROM identity, DDM readings, LOS / Tx fault / Tx disable flags |
| Events | last 24 events: link up and down, speed change, errors, module changes, switch reboot |
| Info | hostname, IP, MAC, firmware version, UniFi controller / uplink / informs. Switch uptime, CPU load and stack headroom on switch builds that have the `health` command |
| Settings | backlight level, screen-off timeout, colour theme (RTLPlayground dark / UniFi Network), whether to query `unifi status` |

## Wiring

Three wires to the switch's console header, 115200 8N1:

```
switch console TX  ->  CYD IO27 (CN1)
switch console RX  <-  CYD IO22 (CN1)
GND                <-> GND
```

The console is a single resource: a second terminal connected to it at the same time will
collide with the monitor. The monitor survives that and re-syncs, but it cannot prevent it.

## Build

Board **ESP32 Dev Module**, 4 MB flash, PSRAM off. Libraries `TFT_eSPI` (2.5.43, with
`ILI9341_2_DRIVER`, `SPI_FREQUENCY 55000000` and `USE_HSPI_PORT` in `User_Setup.h`) and
`XPT2046_Touchscreen`. The fonts are already in the sketch (`fonts.h`).

```
arduino-cli compile --fqbn esp32:esp32:esp32 RTLPlayground_CYD
arduino-cli upload  -p COM7 --fqbn esp32:esp32:esp32 RTLPlayground_CYD
```

385 KB of flash and 56 KB of RAM.

## Polled commands

| Command | Interval | Used for |
|---|---|---|
| `stat` | 1.5 s | links, speed, packet and error counters, learned MACs |
| `temp` | 10 s | ASIC temperature |
| `sfp` | 10 s | module EEPROM and DDM |
| `hostname`, `ip`, `mac`, `version`, `vlan show`, `unifi status`, `health`, `port <n> show` | one command per 6 s, in rotation | Info screen, port names, VLAN and negotiated media in the port card |

`unifi status`, `health` and `port <n> show` do not exist in every switch build. After two
`Unknown command` answers the monitor stops asking for that command and removes its rows
from the display.

## License

GPL-3.0, see `LICENSE`.
