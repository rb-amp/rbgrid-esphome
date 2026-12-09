# Changelog

## v1.3.2 — 2026-12-09

The RBgrid core of firmware 1.3.2. What it brings to the ESPHome build:

### Home Assistant slots: an entity never moves to another circuit by itself
- **A point keeps its slot while it exists.** A node input or a whole node switched off keeps its slot and its
  name; power, current and voltage read unknown and `Online` is off. Switched back on, it is in the same slot.
  **Switching an input off no longer frees its slot** — to free or move a slot, use the commands below (or the
  Slot column of the RBgrid panel, integration 0.2.11).
- **A deleted point's slot waits.** New points take only slots that never held a point; a waiting slot goes to the
  point the user names, or back to the same point id (a node input paired again).
- **The user gives and takes slots:** `{"cmd":"get","section":"ha_slots"}` lists the slots and the points without
  one (with the reason); `{"cmd":"set","section":"ha_slot","unit":"4D22","slot":10}` gives a slot,
  `"slot":null` takes a point's entity off, `"slot":10,"unit":null` frees a waiting slot. Each change goes to the
  event log.
- The HA history of a slot's entities stays with the slot: after a slot is given to another point, its long-term
  statistics continue with the new circuit.
- The slot map from 1.3.1 is read as it is: held slots stay held.

### Numbers never pass to a new owner
- **A new point never gets a deleted point's id** (the hub hands out the next id after the highest ever given).
- **Price-rule ids are the hub's:** a new rule gets an id no rule has had before; an id the client made up is not
  taken. Rules saved by 1.3.1 keep their ids.

### Time zone from Home Assistant
- **A hub that still runs on the default UTC takes Home Assistant's time zone once,** at the first time sync. A zone
  set by hand is kept. If your hub ran without a zone, the day boundary moves at that first sync: hourly energy and
  the Energy dashboard stay right (they are built from hourly records); day and month records closed before the
  switch stay in UTC days, and the zone cost of those hours was booked by UTC hours and is not recalculated.

### Modules
- **A module that answers on the bus but isn't added can be given another address:**
  `{"cmd":"set","section":"i2c","data":{"op":"address","bus":0,"from":80,"to":81}}`, checked by the module's unique
  ID. Moved to `0x50`, it becomes the hub's default module 0 at once.
- **A module can be taken out of the configuration:** `{"op":"remove","module":N}`, the last-numbered one, not module
  0, without points. Before, a module once added stayed configured, and one taken off the bus kept Module Missing on.

### Fixed (core)
- **No sign setting on a BASIC point: fit the clamp along its arrow.** A BASIC module meters one direction, so
  `invert_sign` could only turn a correctly fitted clamp's consumption into export. The hub now refuses it on a BASIC
  point (`409 BASIC_NO_INVERT`) and doesn't apply one set earlier, so a point where it was ticked reads right again from
  the update on. What was booked as export before the update stays as it was. `invert_sign` stays for STD modules.
- **Home Assistant history import past 720 hours.** The series reader read only the newest records, so the rbgrid
  integration's import of older hours came back empty.
- **Nodes keep talking to the hub after its Wi-Fi moves to another channel.** Node peers followed the start-up
  channel, and every send to a node failed until a restart.
- **A reversed clamp on a BASIC module behind a node** is handled as on the hub's own bus: live power 0 (never shown
  as export), the point's `reversed` state, the hour flag REVERSE_LOST and an event.

## v1.3.1 — 2026-12-01

The RBgrid core of firmware 1.3.1 (the first ESPHome release since 1.2.0; it includes the core 1.3.0). What it
brings to the ESPHome build:

### Remote nodes: Node 2
With node firmware 2.0 (released with RBgrid 1.3.1):
- **Node firmware updates from the hub, over ESP-NOW.** The hub downloads the image itself and sends it to the node:
  - to the latest release: `{"action":"ota_check"}` reads the node firmware list of the latest RBgrid release
    (`node_latest`), then `{"action":"ota","mac":…,"latest":true}`;
  - from a link: `{"action":"ota","mac":…,"url":…,"sha256":…}`.
  Progress and the result in `node_ota` of `get espnow`. A transfer that stops halfway leaves the node on its running
  image; a new image that does not start rolls back by itself. An ESPHome update of the hub stops a node transfer
  that has not finished sending.
- **Home Assistant:** the RBgrid integration shows a firmware update entity per Node 2 (with its next release).
- **The node list** shows each node's firmware `version` and `chip`.
- **Up to eight modules and 16 inputs per node,** every channel of a multi-channel module (UI7: all seven).
- **Modules on a node:** `{"action":"module","op":"scan"}` and `{"action":"module","op":"address","from":…,"to":…}`;
  the node keeps each module by its rbAmp UID, so a module at a new address keeps its points and history.
- **A module added to a paired node** brings its points by itself within about a minute of the node's start.

### The standalone hub's flash layout: switch from the standalone firmware over the air
- **One layout for both firmwares.** The component's partition table is now the standalone RBgrid hub's, byte for
  byte (table at `0x10000`, NVS at `0x11000`, the `storage` partition kept), and the core keeps its data in the
  default NVS, as on the standalone hub.
- **A standalone hub (1.3.1 or later) switches to ESPHome over the air** from its web app. It keeps Wi-Fi, points,
  tariff, settings, history and event log; the ESPHome build takes over the network the standalone firmware had saved.
  Back to standalone: upload its `.bin` over the air from ESPHome.
- **A hub coming from 1.2.0 over USB** (factory image, no erase) gets RBgrid's data copied from the 1.2.0 NVS on its
  first start.

### Two I²C buses
- **Up to eight rbAmp modules per hub,** on bus 0, bus 1 or both, in any split.
- **Bus 1** works once you give it its pins: `set i2c` with `"op":"pins","bus":1`, then a restart. The hub checks the
  pair against the board's pin profile; `get i2c` lists the pins the board offers and the pins it keeps for itself.
- **The same address once on each bus.** Each module keeps its own readings.
- **A module moved to the other bus** (`"op":"bus"`, same address) keeps its points and history.
- **Points on bus 1** are created exactly as on bus 0.

### History on a statistics chip (ESP32-S3)
- **An ESP32-S3 hub with a 16 MB W25Q128 statistics chip** (GPIO 12 MISO, 13 MOSI, 14 CLK, 15 CS) keeps history for
  **49 points**; the hub's own flash keeps 12. The hub finds the chip at boot; no setup.
- `get schema` names the storage: `stats_media` (`external` on the chip, `internal` in the hub's own flash) and
  `history_slots`.

### Firmware updates from Home Assistant
- **A `Firmware` update entity** in the ready-made configs: HA shows the installed and the latest RBgrid for ESPHome
  release, and **Install** puts the new image on over the air. The hub checks the release every 6 hours; nothing installs
  without the button. Your own config gets it with the `http_request:`, `ota: - platform: http_request` and `update:`
  blocks of the ready-made configs.

### Core storage
- **Many points:** the open-hour images and the lifetime-totals snapshot live in the config file system, so NVS, which
  RBgrid now shares with ESPHome, keeps room with any number of points.
- `get schema` adds `idf_target` (`esp32` / `esp32s3`); `hw_profile` follows the chip.

### Home Assistant entities
- **Energy in kWh** (the core still counts Wh; the component divides). A hub already added to HA shows kWh right
  after the update, and its long-term energy statistics carry on as one series, converted to kWh. Nothing needs to
  be removed or added again. A unit set by hand in an entity's settings stays until it is cleared there.
- **`Module Missing` and `Node Offline`** are problem sensors.
- **`Cost today` / `Export value today`** are monetary.
- **`Free heap`** reports as data size.
- Entity names stay as in 1.2.0, so HA keeps its entity ids.

### Fixed
- **A freshly installed hub creates points at once.** In 1.2.0 the first start after an install failed the core's
  storage setup (the ESPHome partition table has no web-app partition), and points could be created only after the
  hub had been restarted once.
- **History in the current record format.** The 1.2.0 images kept history in the older record format (the package
  build had dropped the current one). 1.3.1 converts that history on its first start, about a minute after the
  update; the event log says "history from ESPHome 1.2.0 (v3 records) — migrating to v4", and history reads answer
  once `storage_state` is `ready`. The stored records stay as they were.
- **From the RBgrid core 1.2.1–1.3.0:**
  - a point added without a restart books each hour whole;
  - import peaks with one point per phase net the phases within the 15-min period;
  - a price push is stored whole or not at all;
  - history never serves a damaged record;
  - the price stores live in the file system, not in NVS.

### Upgrade notes
- **From 1.2.0: one USB install of the factory image, without erasing.** The new layout can't be put on over the air;
  a 1.2.0 hub that tries returns to 1.2.0 by itself. History, points and settings stay; set Wi-Fi again.
- From 1.3.1 to later releases: over the air. Configuration, points, node pairings and history stay. A hub that came
  from 1.2.0 (by the USB install above) converts its history once (see Fixed), and an ESP32-S3 hub with the statistics
  chip moves it onto the chip.
- Bus 1 stays off until its pins are set, so a hub with every module on bus 0 works as before.

## v1.2.0 — 2026-11-11

First release of RBgrid for ESPHome.

### What it does
- **The RBgrid metering core as an ESPHome external component:**
  - rbAmp I²C modules, up to 8 on one bus;
  - live power per point, 15-minute periods;
  - history on the hub's flash;
  - the tariff plan with time-of-use zones, taxes, fees, VAT and net metering;
  - remote ESP-NOW nodes.
- **Dynamic (spot) prices:**
  - Energy-Charts, Nord Pool, Elpriset just nu, Hva koster strømmen, EnergyZero, Octopus Agile, or Home Assistant as the source;
  - a primary and a backup source, then the plan;
  - a 40-day log of every applied price.
- **Cheap windows (up to 8 rules) and a price notification.** The hub switches nothing itself; HA automations read the
  windows and flags.
- **Import peaks** per billing cycle, for capacity tariffs (metering only).
- **Home Assistant:**
  - entities for the system and 12 point slots (a slot's entities start disabled until a point takes it);
  - the `rbgrid_cmd` action for all configuration;
  - `esphome.rbgrid_event` events with a `seq` cursor.
- **Ready-made images** for ESP32-WROVER and ESP32-S3 N16R8:
  - install from the browser;
  - Wi-Fi over Improv or the setup access point (`rbgrid-hub-xxxxxx`, password `RBGRID123`; change it after adoption);
  - updates over the air.
- **Planned restarts** (OTA, restart from HA) keep the open hour and the lifetime totals.

### Known behaviour
- While the core is starting (a few seconds after a boot), `rbgrid_cmd` answers `[code=STARTING]`; repeat the command.
