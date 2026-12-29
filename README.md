# honeywell-ecp-bus

The Honeywell/Ademco ECP keypad bus for Vista alarm panels, as an ESP-IDF component: bus timing,
framing, keypad and AUI writes, and expander, RF receiver and long-range radio emulation.

Used by [esphome-vistaECP-idf](https://github.com/pletch/esphome-vistaECP-idf) and by the
esphome-vistaTS touchscreen. Each pins a commit of this repo and downloads it when it builds, so a
change here reaches a project only when that project's pin is updated.

It does not depend on ESPHome, so any ESP-IDF project can use it. It is not an ESPHome external
component: do not list it under `external_components:`.

Not affiliated with Honeywell or Resideo. Their names appear only to say which panels this works
with.

## Using it

```python
esp32.add_idf_component(name="honeywell-ecp-bus", repo="https://github.com/pletch/honeywell-ecp-bus.git", ref="<commit>")
```

```cpp
#include "ecp_bus/vista_bus.h"
#include "ecp_bus/ecp_log.h"
```

The app must set `CONFIG_FREERTOS_HZ=1000`, `CONFIG_ESP_TIMER_SUPPORTS_ISR_DISPATCH_METHOD` and
`CONFIG_UART_ISR_IN_IRAM`. Nothing is logged until the app calls `ecp_set_log_hook()`.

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

## License

GNU Lesser General Public License v2.1 (`COPYING.LESSER`). Derived from
[esphome-vistaECP](https://github.com/Dilbert66/esphome-vistaECP), copyright (C) 2020 Alain Turbide.
