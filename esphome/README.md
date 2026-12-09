# RBgrid for ESPHome

The RBgrid metering core as an ESPHome external component. It turns an ESP32 hub with rbAmp measurement modules into
an RBgrid hub that Home Assistant talks to over the ESPHome native API. Everything is metered, stored and priced on
the hub, as in the standalone RBgrid firmware:
- live power per circuit and 15-min periods;
- history on the hub's flash;
- the tariff engine, with dynamic prices and cheap windows;
- remote ESP-NOW nodes.

Home Assistant is the interface.

**Status:** 1.3.2. Repository: https://github.com/rb-amp/rbgrid-esphome. Licence: MIT,
© Zhuhai RobotDyn Technology Co., Ltd. Home Assistant integration: https://github.com/rb-amp/rbgrid-ha.

## How it differs from the standalone firmware

| | Standalone RBgrid | RBgrid for ESPHome |
|---|---|---|
| Wi-Fi, OTA, clock (SNTP), logs | RBgrid | ESPHome |
| Web app, REST, WebSocket, MQTT | yes | no (not in this package) |
| Configuration | web app / REST / MQTT | the `rbgrid_cmd` action (Home Assistant panel) |
| Live values | telemetry | ESPHome entities |
| History, tariffs, dynamic prices, nodes | yes | yes, same core |

The metering core is the same code. The package leaves out RBgrid's own web server, WebSocket, MQTT, Wi-Fi manager and
the bench tools.

## Requirements

- **Hub:** **16 MB flash and PSRAM** (required: the core keeps its large tables in PSRAM). Ready-made images:
  - ESP32-S3 N16R8 (octal PSRAM): every RBgrid hub board (HUB-S3, HUB-S3-MINI) is this one, so take the `esp32s3` image;
  - ESP32-WROVER (quad PSRAM): for a hub you built yourself on a WROVER module.
- **Measurement:** rbAmp I²C modules (see [rbamp.com](https://www.rbamp.com/?utm_source=github&utm_medium=referral&utm_campaign=rbgrid)), up to 8 per hub on two I²C buses, in any split.
  - Bus 0 pins: ESP32 **SDA 25 / SCL 26**; ESP32-S3 **SDA 8 / SCL 9**.
  - Bus 1 works once you give it its pins: `{"cmd":"set","section":"i2c","data":{"op":"pins","bus":1,"sda":…,"scl":…}}`,
    then a restart. `get i2c` lists the pins the board offers (`pins_ok`) and the ones it keeps (`pins_reserved`).
- **History:** 12 points keep history in the hub's own flash. An ESP32-S3 hub with a 16 MB W25Q128 statistics chip
  (GPIO 12 MISO, 13 MOSI, 14 CLK, 15 CS) keeps history for 49 points: the hub finds the chip at boot.
  - Remote modules can hang off ESP-NOW nodes: Node 2.0 (ESP32-S3, up to 8 modules, firmware updates from the hub) or Node 1.5 (ESP32); see the RBgrid `node2/` and `node/` READMEs.
- **Your own build only:** ESPHome 2026.5.3 or later, framework ESP-IDF. The ready-made images need neither ESPHome nor a compiler.
- **Home Assistant 2026.1** or later: the action responses that `rbgrid_cmd` uses.

## Install

### Ready-made firmware (recommended)

1. **Flash from the browser.** ESPHome or a compiler is not needed. Download the factory image for your chip from the
   [latest release](https://github.com/rb-amp/rbgrid-esphome/releases/latest):
   - `rbgrid-esphome-esp32-v1.3.2.factory.bin` for an ESP32-WROVER;
   - `rbgrid-esphome-esp32s3-v1.3.2.factory.bin` for an ESP32-S3 N16R8.

   Open <https://web.esphome.io> in Chrome or Edge, connect the hub over USB, press **Connect**, then **Install** and
   pick the file. The release also carries `manifest.json` (for an ESP Web Tools install button) and `SHA256SUMS`.
   With esptool, flash a factory image at `0x0`.
2. **Wi-Fi.** The image carries no network. Set it in one of two ways:
   - right after flashing, web.esphome.io offers to set your network and password (Improv over USB);
   - or join the hub's own access point (`rbgrid-hub-xxxxxx`, password `RBGRID123`) and pick your network on the page
     that opens.
3. **Home Assistant** finds the hub. Add it in the **ESPHome** integration first: one click, no key to type (the ready-made image
   has no API encryption key). Then install **RBgrid** via HACS: custom repository
   `https://github.com/rb-amp/rbgrid-ha` (category Integration), then Settings → Devices & services → Add integration →
   RBgrid. A hub on this component is also found automatically. Issues: https://github.com/rb-amp/rbgrid-ha/issues.
   The hub takes Home Assistant's time zone by itself on the first connection, while its own zone is still the default UTC;
   check it, and the currency, in the integration's RBgrid panel. Its own README covers the wizard,
   the Energy dashboard and prices from HA.
4. **Updates** come over the air. In Home Assistant, the hub's **Firmware** entity shows the installed and the latest
   release; press **Install** (the hub checks for a new release every 6 hours). Without HA: upload the release's
   `.ota.bin` from a computer with ESPHome, `esphome upload rbgrid-hub-esp32s3.yaml --device <hub address> --file <.ota.bin>`.

**Adopting the hub in the ESPHome dashboard is optional.** The steps above work without it. Adopt the hub when you
want your own YAML, an API encryption key or to install updates from the dashboard.

Several hubs in one home are fine: each gets its own name (`rbgrid-hub-` + the last six digits of its MAC).

### Your own build

To change the configuration, **adopt** the hub in the ESPHome dashboard (it offers "Adopt" for a hub it finds), or
start from `rbgrid-hub-esp32.yaml` / `rbgrid-hub-esp32s3.yaml` in `esphome/`. They take the component from this
repository:

```yaml
external_components:
  - source:
      type: git
      url: https://github.com/rb-amp/rbgrid-esphome
      ref: v1.3.2
      path: esphome/components
    components: [rbgrid]
```

The component builds the metering core from `components/` of the same checkout, and brings its own partition table
(16 MB flash required): the standalone RBgrid hub's layout, with the partition table at `0x10000` and the app at
`0x20000`. **Do the first USB install with the ready-made factory image** (see *Install* above), then put your own
build on over the air: `esphome run <config>.yaml` with the hub on the network, or Install → Wirelessly in the
dashboard. ESPHome's own USB paths (`esphome run`/`upload` to a serial port, and Manual download → Factory format)
write the app at `0x10000`, where this layout keeps the partition table. If you must flash your build over USB, use
esptool with the offsets from the build's `flasher_args.json`.

## Configuration (YAML)

Keep these blocks as in the examples. Each of them is needed:

```yaml
esphome:
  name: rbgrid-hub            # any name; the HA action becomes esphome.<name>_rbgrid_cmd
  project:
    name: rbgrid.hub          # must start with "rbgrid": the HA integration discovers hubs by it
    version: 1.3.2
esp32:
  flash_size: 16MB
  framework:
    type: esp-idf
    advanced:
      loop_task_stack_size: 16384   # rbgrid_cmd runs in the loop task; 8 KB (default) overflows
psram:                        # required
wifi:
  power_save_mode: none       # ESP-NOW nodes need the radio awake
  reboot_timeout: 0s          # a meter must not restart because Wi-Fi is down
api:
  reboot_timeout: 0s
  actions:
    - action: rbgrid_cmd      # the whole RBgrid configuration goes through this action
      variables: { command: string }
      then:
        - lambda: 'id(rb).run_command(command);'
        - api.respond:
            success: !lambda 'return id(rb).last_ok();'
            error_message: !lambda 'return id(rb).last_error();'
            data: !lambda 'id(rb).fill_reply(root);'
ota:
  - platform: esphome
time:
  - platform: sntp            # the system clock; RBgrid's tariff days use its own time zone (rbgrid_cmd "time")
    timezone: UTC0
  - platform: homeassistant   # optional: a hub still on UTC takes HA's time zone once (homeassistant_time_id below)
    id: ha_time
    timezone: UTC0
external_components:          # the component, as under "Your own build"
  - source:
      type: git
      url: https://github.com/rb-amp/rbgrid-esphome
      ref: v1.3.2
      path: esphome/components
    components: [rbgrid]
rbgrid:
  id: rb                      # the id the action above calls
  homeassistant_time_id: ha_time
```

The complete working configuration is `rbgrid-hub-esp32s3.yaml` (or `rbgrid-hub-esp32.yaml`) in this folder: start from it.

The ready-made configs add what a hub flashed from the browser needs: `name_add_mac_suffix: true`, `wifi: ap:` with
`captive_portal:`, `improv_serial:` (Wi-Fi over USB right after flashing) and `dashboard_import:` (adopt in ESPHome).

**The `rbgrid:` block:**

| Option | Default | Meaning |
|---|---|---|
| `id` | — | used by the action above (`rb` in the examples) |
| `currency` | `EUR` | label of the money entities; must match the tariff plan's currency (HA does not convert) |
| `point_slots` | `12` | fixed number of point entity groups; points take free slots at runtime, no YAML change |
| `slot_current` / `slot_voltage` / `slot_cost` / `slot_online` | `true` / `false` / `false` / `true` | extra entities per slot; the ready-made configs set `slot_cost: true` (a Cost entity per point) |
| `slot_devices` | `false` | each slot under its own HA sub-device `rbgrid_point_<n>` (declare them under `esphome: devices:`, as in the examples) |
| `slots_disabled_by_default` | `false` | slot entities start disabled in HA until a point takes the slot (`true` in the ready-made configs) |
| `events` | `true` | send event-log lines to HA as `esphome.rbgrid_event` |
| `nvs_partition` | `nvs` | the NVS partition the core keeps its data in (energy anchors, settings); the default NVS, shared with ESPHome, as on the standalone hub |
| system entities | — | `power`, `energy_in`, `energy_out`, `energy_day_in`, `energy_day_out`, `cost_total`, `revenue_total`, `cost_day`, `revenue_day`, `buy_price`, `sell_price`, `provider_price`, `tariff_zone`, `price_state`, `price_source`, `price_valid_until`, `config_version`, `time_valid`, `tariff_placeholder`, `external_price`, `modules_total`, `modules_online`, `nodes_total`, `nodes_online` |

The component also sets the ESP-IDF options the core needs:
- RBgrid's own interfaces off;
- PSRAM allocation rules;
- TLS buffers in PSRAM, the full certificate bundle and certificate date checks;
- an IRAM-safe I²C interrupt and the rbAmp I²C timeout.

**Entity names:** keep the names of the examples:
- `Grid power`, `Energy in`, `Energy out`, `Cost`, `Export value`;
- the `… today` sensors;
- the per-point names under each point device (`Name`, `Power`, `Energy in`, `Energy out`, `Current`, `Voltage` with
  `slot_voltage`, `Cost`, `Online`);
- `Reset reason`, `Free heap`.

The Home Assistant integration finds them by name, for its Overview and the Energy dashboard. Change entity ids in HA
if you like, not the names in the YAML.

**Point slots in the ready-made image** start **disabled** in HA (`slots_disabled_by_default: true`), except each slot's
`Name`: a fresh hub shows the hub's own entities and twelve empty point names. When ESPHome asks you to name the
hub's devices at adoption, it lists the hub and the twelve point slots: press **Skip and finish**, the names come from the points. A slot's entities are enabled when a point takes the slot — by the RBgrid integration
when you create the point in its panel, or by hand: HA → the "Point N" device → its entities → **Enabled**.

**Partitions** (the component's `partitions_rbgrid.csv`, 16 MB; set automatically unless your YAML gives `esp32: partitions:`):
- two 3 MB app slots;
- 4 MB `stats` (history, unless an ESP32-S3 statistics chip holds it);
- `storage` (the standalone hub's web app; this build leaves it alone), `logs` (the event log, kept across restarts)
  and `config`;
- NVS at `0x11000`, the partition table at `0x10000`.

The table is the standalone hub's, byte for byte. That is what lets a standalone hub switch to ESPHome over the air,
and back.

## Using it

- **From Home Assistant:** the RBgrid panel covers points, sensors, modules, tariffs, prices, cheap windows, nodes and
  time.
- **Directly:** call the action `esphome.<name>_rbgrid_cmd` with a JSON command, e.g.
  `{"cmd":"get","section":"units"}`. Full reference: [`RBGRID_CMD.md`](RBGRID_CMD.md).
  - Errors come back as the action's error, prefixed `[field=…][code=…]`.
  - Replies over 4 KB come in parts.
  - Reply schemas: [`schemas/`](schemas/).
- **Events:** `esphome.rbgrid_event` with `kind`, `level`, `message`, `seq`. Use them for automations and blueprints.
  After a reconnect, read what was missed with `get events` from the last `seq`.
- **Energy dashboard:** `Energy in` / `Energy out` (lifetime, `total_increasing`) and `Cost` / `Export value`
  (lifetime, monetary `total`).
  - The `… today` sensors restart at local midnight; they are for display, not for statistics.

## Coming from the standalone RBgrid firmware

A hub on the standalone firmware **1.3.1 or later** switches to ESPHome over the air, from its web app: firmware update
page → switch to ESPHome, with the `.ota.bin` for its chip (`esp32s3` on every RBgrid hub board).
- The hub keeps its Wi-Fi, points, tariff, settings, history and event log, and comes back on the same network.
- Home Assistant then finds it in the ESPHome integration as `rbgrid-hub-xxxxxx`; continue from *Install*, step 3.
- The standalone firmware takes only RBgrid-for-ESPHome images of 1.3.1 or later; anything else is refused and the
  hub keeps running.
- Back to the standalone firmware: upload its `.bin` over the air from ESPHome (`esphome upload <config>.yaml
  --device <hub> --file <standalone>.bin`), or flash it over USB.

## Updating

- Over the air, with `esphome upload … --file <.ota.bin>` or from the dashboard for an adopted hub (see *Install*, step 4).
  Before the restart the hub flushes the open hour and saves the lifetime totals, and the boot line reads "planned restart".
- **From the standalone RBgrid firmware 1.3.1:** the switch step in its web app, over the air (see *Coming from the
  standalone RBgrid firmware*).
- A new image that resets within about a minute after booting is rolled back by ESPHome's safe mode. Let the hub run
  a minute before restarting it again.
- A stats-format migration, when an update carries one, waits until the new image is confirmed.
- **From 1.2.0: one USB install.** 1.3.1 changed the flash layout to the standalone hub's, so a hub on 1.2.0 can't
  take 1.3.1 or later over the air (the new image finds no partition table and the hub returns to 1.2.0 by itself).
  Flash the current factory image over USB once, **without erasing**: history, points and settings stay, and the hub copies
  RBgrid's data from the 1.2.0 NVS on its first start. Set Wi-Fi again (Improv or the access point). Updates after
  that come over the air as before.

## Troubleshooting

- **Event log:** `{"cmd":"get","section":"events","level":"all"}`.
  - `FAIL …` lines name the problem.
  - Each boot logs its reset reason; a "NOT planned" software reset or a panic is worth reporting.
  - At start it logs `heap at hub start`.
- **Nodes read offline although powered and paired:** check `{"cmd":"get","section":"espnow"}` → `running` and
  `inject_age_ms`. `-1` means the hub's node-data task is not running; report it with the event log.
- **Modules not found:**
  - check the bus pins (above) and the module addresses (`get i2c`);
  - change modules with the hub off;
  - a module left unpowered on the bus blocks the whole bus.
- **The panel is empty, or "action not found":** check the `api: actions:` block and the `project: name: rbgrid…` line.

## Known limits

- Currency: the money entities carry the currency set at build time (`currency:`, EUR in the ready-made images); the values are in the tariff plan's currency. Keep the two the same: for a plan in another currency, build your own config with that `currency:`. HA does not convert.
- A point slot freed and taken by a new point continues that slot's lifetime entities. HA statistics can show a step
  there; prefer the per-point series the integration imports.
- The ESPHome build has no web app. To use the RBgrid web app, run the standalone firmware instead.
- ESPHome's USB paths fail for this partition table: Manual download → Factory format, and `esphome run`/`upload` to
  a serial port. They put the app at 0x10000, where this layout keeps the partition table; the app is at 0x20000. Use
  the release's factory image for the first USB install, then over-the-air updates.
