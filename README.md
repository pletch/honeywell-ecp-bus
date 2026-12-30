# honeywell-ecp-bus

The Honeywell/Ademco ECP keypad bus for Vista alarm panels, as an ESP-IDF component: bus timing,
framing, keypad and AUI writes, and expander, RF receiver and long-range radio emulation.

**Looking to connect your alarm to Home Assistant?** You want
[esphome-vistaECP-idf](https://github.com/pletch/esphome-vistaECP-idf), not this repo. It downloads this
code by itself.

Used by [esphome-vistaECP-idf](https://github.com/pletch/esphome-vistaECP-idf) and by
[esphome-vistaTS](https://github.com/pletch/esphome-vistaTS), a wall touchscreen for the
Vista-20P. Each pins a commit of this repo and downloads it when it builds, so a
change here reaches a project only when that project's pin is updated.

It does not depend on ESPHome, so any ESP-IDF project can use it. It is not an ESPHome external
component: do not list it under `external_components:`.

Not affiliated with Honeywell or Resideo. Their names appear only to say which panels this works
with.

## Tested on

| Panel | Chip | Project |
|---|---|---|
| Vista-20P | ESP32-S3 | esphome-vistaECP-idf |
| Vista-20P | ESP32-P4 | [esphome-vistaTS](https://github.com/pletch/esphome-vistaTS) |
| Vista-20SE, with `LEGACY_SE_PROTOCOL` | ESP32-S3 | esphome-vistaECP-idf |

The SE panel was tested before this code moved to its own repo; since then the SE version has only been
compiled. Builds use ESP-IDF 6.1.1. Other panels and chips are untested.

## Using it

In an ESPHome component's `__init__.py`:

```python
esp32.add_idf_component(name="honeywell-ecp-bus", repo="https://github.com/pletch/honeywell-ecp-bus.git", ref="<commit>")
```

In a plain ESP-IDF project, in `main/idf_component.yml`:

```yaml
dependencies:
  honeywell-ecp-bus:
    git: https://github.com/pletch/honeywell-ecp-bus.git
    version: "<commit>"
```

This example only listens. It prints each packet from the panel:

```cpp
#include <cstdio>

#include "ecp_bus/ecp_log.h"
#include "ecp_bus/vista_bus.h"

static void log_line(EcpLogLevel level, const char *tag, int line, const char *format, va_list args) {
  printf("[%s:%d] ", tag, line);
  vprintf(format, args);
  printf("\n");
}

extern "C" void app_main() {
  ecp_set_log_hook(log_line);

  static VistaBus bus;
  // First argument: true if the RX pin follows the Yellow wire, false if your interface inverts it.
  bus.set_line_inversion(true, true);
  bus.begin(1, 16, 15);  // UART, RX pin (Yellow), TX pin (Green)

  char data[sizeof(ReceivedPacket::payload)];
  int len, type, source;
  while (true) {
    // Waits for a packet. Type -1 is only a wake-up, with no data.
    if (!bus.read_packet(data, len, type, source, true) || type < 0)
      continue;
    for (int i = 0; i < len; i++)
      printf("%02X ", static_cast<uint8_t>(data[i]));
    printf("\n");
  }
}
```

The bus runs at about 12 V, so it needs an interface circuit: **never connect its wires straight to the
ESP32**. Take care with the output too, as some packets carry the codes typed at keypads.

The app must set `CONFIG_FREERTOS_HZ=1000`, `CONFIG_ESP_TIMER_SUPPORTS_ISR_DISPATCH_METHOD` and
`CONFIG_UART_ISR_IN_IRAM`. Nothing is logged until the app calls `ecp_set_log_hook()`.

Bytes from the panel that match no known message arrive as one packet per burst, with source
`PacketType::UNRECOGNIZED`. They are rare on a healthy bus, so they are worth counting.

Build flags, which must reach this component and the app alike:

| Flag | Effect |
|---|---|
| `LEGACY_SE_PROTOCOL` | SE-series panels instead of the 20P series |
| `ECP_BUS_DEBUG_LOG` | Forwards extra packets for logging |
| `ECP_BUS_DEBUG_PULSE` | Captures raw pulse timings; needs `esp_driver_rmt` in the build |

## Trying a change

Set `ecp_bus_path` in either project's YAML to a local copy of this repo. The folder must be
called `honeywell-ecp-bus`, as ESP-IDF takes the component's name from it. Once the change works, commit and
push here, then update `ECP_BUS_REF` in each project's `__init__.py` and take the setting out.

## Disclaimer

This is hobby code, **not UL-listed or certified** for burglary, fire or any other use, and it must not
be relied on for safety. You connect it to an alarm system at your own risk. To the extent the law
allows, the author accepts no responsibility for any effect on that system or its monitoring, including
missed or false alarms, damage, injury, or loss. It comes without warranty of any kind; the license
below has the full terms.

## License

GNU Lesser General Public License v2.1 (`COPYING.LESSER`). Derived from
[esphome-vistaECP](https://github.com/Dilbert66/esphome-vistaECP), copyright (C) 2020 Alain Turbide.
