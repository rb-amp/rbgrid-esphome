# SPDX-FileCopyrightText: 2025-2026 Zhuhai RobotDyn Technology Co., Ltd.
# SPDX-License-Identifier: MIT
"""RBgrid metering core as an ESPHome external component (pilot).

The RBgrid core (components/rbpower + components/rbgrid_app of the RBgrid tree) is added as ESP-IDF
components with every RBgrid interface compiled out: ESPHome owns Wi-Fi, the API, OTA and logging.

Points are published through a fixed grid of slots declared once (`point_slots: N`): a new point takes the
first slot that never held a point; a point keeps its slot while it exists, switched off included; a deleted
point's slot waits for the user (`set ha_slot`), so an entity never moves to another circuit by itself. The map
survives restarts. Adding a module, a point or a node never needs a YAML change or a rebuild.
"""
import os
from pathlib import Path

import esphome.codegen as cg
import esphome.config_validation as cv
import esphome.final_validate as fv
from esphome.components import binary_sensor, esp32, ota, sensor, text_sensor
from esphome.components import time as time_
from esphome.core import HexInt
from esphome.const import (
    CONF_DISABLED_BY_DEFAULT,
    CONF_ID,
    CONF_NAME,
    DEVICE_CLASS_CONNECTIVITY,
    DEVICE_CLASS_CURRENT,
    DEVICE_CLASS_ENERGY,
    DEVICE_CLASS_MONETARY,
    DEVICE_CLASS_POWER,
    DEVICE_CLASS_PROBLEM,
    DEVICE_CLASS_VOLTAGE,
    ENTITY_CATEGORY_DIAGNOSTIC,
    STATE_CLASS_MEASUREMENT,
    STATE_CLASS_TOTAL,
    STATE_CLASS_TOTAL_INCREASING,
    UNIT_AMPERE,
    UNIT_VOLT,
    UNIT_WATT,
)

CODEOWNERS = ["@robotdyn-dimmer"]
DEPENDENCIES = ["esp32", "wifi", "psram"]
AUTO_LOAD = ["sensor", "text_sensor", "binary_sensor", "json"]

CONF_RBGRID_PATH = "rbgrid_path"
CONF_NVS_PARTITION = "nvs_partition"
CONF_POWER = "power"
CONF_ENERGY_IN = "energy_in"
CONF_ENERGY_OUT = "energy_out"
CONF_POINT_SLOTS = "point_slots"
CONF_SLOTS = "slots"
CONF_POINT_NAME = "point_name"
CONF_CURRENT = "current"
CONF_VOLTAGE = "voltage"
CONF_SLOT_CURRENT = "slot_current"
CONF_SLOT_VOLTAGE = "slot_voltage"
CONF_SLOT_DEVICES = "slot_devices"
CONF_SLOT_COST = "slot_cost"
CONF_COST = "cost"
CONF_DEVICE_ID = "device_id"
CONF_CURRENCY = "currency"
CONF_HOMEASSISTANT_TIME_ID = "homeassistant_time_id"   # HA clock: a hub still on UTC takes HA's zone once
CONF_ENERGY_DAY_IN = "energy_day_in"
CONF_ENERGY_DAY_OUT = "energy_day_out"
CONF_COST_TOTAL = "cost_total"
CONF_REVENUE_TOTAL = "revenue_total"
CONF_COST_DAY = "cost_day"
CONF_REVENUE_DAY = "revenue_day"
CONF_BUY_PRICE = "buy_price"
CONF_SELL_PRICE = "sell_price"
CONF_TARIFF_ZONE = "tariff_zone"
CONF_PRICE_STATE = "price_state"
CONF_PRICE_SOURCE = "price_source"
CONF_PRICE_VALID_UNTIL = "price_valid_until"
CONF_PROVIDER_PRICE = "provider_price"
CONF_CONFIG_VERSION = "config_version"
CONF_TIME_VALID = "time_valid"
CONF_TARIFF_PLACEHOLDER = "tariff_placeholder"
CONF_EXTERNAL_PRICE = "external_price"
CONF_EVENTS = "events"
CONF_ONLINE = "online"
CONF_SLOT_ONLINE = "slot_online"
CONF_SLOTS_DISABLED = "slots_disabled_by_default"
CONF_MODULES_TOTAL = "modules_total"
CONF_MODULES_ONLINE = "modules_online"
CONF_NODES_TOTAL = "nodes_total"
CONF_NODES_ONLINE = "nodes_online"
CONF_MODULE_MISSING = "module_missing"
CONF_NODE_OFFLINE = "node_offline"
_COUNT = dict(accuracy_decimals=0, entity_category=ENTITY_CATEGORY_DIAGNOSTIC, state_class=STATE_CLASS_MEASUREMENT)
UNIT_KILOWATT_HOURS = "kWh"   # HA Energy convention; the core counts Wh, the component divides by 1000
MAX_SLOTS = 64

rbgrid_ns = cg.esphome_ns.namespace("rbgrid")
RBgridComponent = rbgrid_ns.class_("RBgridComponent", cg.Component)

# RBgrid tree root: this file is <root>/esphome/components/rbgrid/__init__.py
_DEFAULT_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))

_POWER = dict(unit_of_measurement=UNIT_WATT, accuracy_decimals=1,
              device_class=DEVICE_CLASS_POWER, state_class=STATE_CLASS_MEASUREMENT)
_ENERGY = dict(unit_of_measurement=UNIT_KILOWATT_HOURS, accuracy_decimals=3,
               device_class=DEVICE_CLASS_ENERGY, state_class=STATE_CLASS_TOTAL_INCREASING)

_CURRENT = dict(unit_of_measurement=UNIT_AMPERE, accuracy_decimals=3,
                device_class=DEVICE_CLASS_CURRENT, state_class=STATE_CLASS_MEASUREMENT)
_VOLTAGE = dict(unit_of_measurement=UNIT_VOLT, accuracy_decimals=1,
                device_class=DEVICE_CLASS_VOLTAGE, state_class=STATE_CLASS_MEASUREMENT)

SLOT_SCHEMA = cv.Schema(
    {
        cv.Required(CONF_POINT_NAME): text_sensor.text_sensor_schema(),
        cv.Required(CONF_POWER): sensor.sensor_schema(**_POWER),
        cv.Required(CONF_ENERGY_IN): sensor.sensor_schema(**_ENERGY),
        cv.Required(CONF_ENERGY_OUT): sensor.sensor_schema(**_ENERGY),
        cv.Optional(CONF_CURRENT): sensor.sensor_schema(**_CURRENT),
        cv.Optional(CONF_VOLTAGE): sensor.sensor_schema(**_VOLTAGE),
        cv.Optional(CONF_COST): cv.valid,   # validated in _system_schema (unit = currency)
        cv.Optional(CONF_ONLINE): binary_sensor.binary_sensor_schema(
            device_class=DEVICE_CLASS_CONNECTIVITY, entity_category=ENTITY_CATEGORY_DIAGNOSTIC),
    }
)


def _money(currency, total):
    """Money: monetary + `total` for lifetime figures (HA refuses total_increasing for monetary). The day figures
    restart at midnight and ESPHome has no last_reset, so they are monetary with no state class: HA and an assistant
    read them as money, and long-term statistics come from the lifetime figures (the Energy dashboard uses those)."""
    if total:
        return dict(unit_of_measurement=currency, accuracy_decimals=4,
                    device_class=DEVICE_CLASS_MONETARY, state_class=STATE_CLASS_TOTAL)
    return dict(unit_of_measurement=currency, accuracy_decimals=4, device_class=DEVICE_CLASS_MONETARY)


def _system_schema(config):
    """Schemas whose unit depends on `currency:` (validated after it is known)."""
    cur = str(config.get(CONF_CURRENCY, "EUR")).upper()
    config = dict(config)
    config[CONF_CURRENCY] = cur
    schema = cv.Schema(
        {
            cv.Optional(CONF_COST_TOTAL): sensor.sensor_schema(**_money(cur, True)),
            cv.Optional(CONF_REVENUE_TOTAL): sensor.sensor_schema(**_money(cur, True)),
            cv.Optional(CONF_COST_DAY): sensor.sensor_schema(**_money(cur, False)),
            cv.Optional(CONF_REVENUE_DAY): sensor.sensor_schema(**_money(cur, False)),
            cv.Optional(CONF_BUY_PRICE): sensor.sensor_schema(unit_of_measurement=f"{cur}/kWh", accuracy_decimals=4,
                                                              state_class=STATE_CLASS_MEASUREMENT),
            cv.Optional(CONF_SELL_PRICE): sensor.sensor_schema(unit_of_measurement=f"{cur}/kWh", accuracy_decimals=4,
                                                               state_class=STATE_CLASS_MEASUREMENT),
            cv.Optional(CONF_PROVIDER_PRICE): sensor.sensor_schema(unit_of_measurement=f"{cur}/kWh", accuracy_decimals=4,
                                                                   state_class=STATE_CLASS_MEASUREMENT),
        },
        extra=cv.ALLOW_EXTRA,
    )
    config = schema(config)
    slot_cost = sensor.sensor_schema(**_money(cur, True))
    slots = []
    for sl in config.get(CONF_SLOTS, []):
        sl = dict(sl)
        if CONF_COST in sl:
            sl[CONF_COST] = slot_cost(sl[CONF_COST])
        slots.append(sl)
    if CONF_SLOTS in config:
        config[CONF_SLOTS] = slots
    return config


def _expand_slots(config):
    """`point_slots: N` → N slot entries with generated names, unless `slots:` is given explicitly."""
    config = dict(config)
    n = config.pop(CONF_POINT_SLOTS, 12)
    with_i = config.pop(CONF_SLOT_CURRENT, True)
    with_v = config.pop(CONF_SLOT_VOLTAGE, False)
    devices = config.pop(CONF_SLOT_DEVICES, False)
    with_cost = config.pop(CONF_SLOT_COST, False)
    with_online = config.pop(CONF_SLOT_ONLINE, True)
    # ready-made image: the slots' entities start disabled in HA (an "Enabled" switch per entity); the RBgrid
    # integration enables a slot when a point takes it, a plain-ESPHome user switches it on in HA
    off = config.pop(CONF_SLOTS_DISABLED, False)
    if CONF_SLOTS not in config:
        slots = []
        for i in range(1, n + 1):
            # slot_devices: each slot's entities belong to the sub-device `rbgrid_point_<i>` (declared under
            # `esphome: devices:`), so HA shows every point as its own device; entity names are then short.
            def ent(label, i=i):
                e = ({CONF_NAME: label.capitalize(), CONF_DEVICE_ID: f"rbgrid_point_{i}"} if devices
                     else {CONF_NAME: f"Point {i} {label}"})
                if off and label != "name":   # the Name stays on: integrations see which slot holds a point at once
                    e[CONF_DISABLED_BY_DEFAULT] = True
                return e
            sl = {
                CONF_POINT_NAME: ent("name"),
                CONF_POWER: ent("power"),
                CONF_ENERGY_IN: ent("energy in"),
                CONF_ENERGY_OUT: ent("energy out"),
            }
            if with_i:
                sl[CONF_CURRENT] = ent("current")
            if with_v:
                sl[CONF_VOLTAGE] = ent("voltage")
            if with_cost:
                sl[CONF_COST] = ent("cost")
            if with_online:
                sl[CONF_ONLINE] = ent("online")
            slots.append(sl)
        config[CONF_SLOTS] = slots
    return config


def _require_vfs_dir(config):
    """littlefs (config, logs) needs VFS directory support; ESPHome turns it off unless asked, during validation."""
    esp32.require_vfs_dir()
    return config


CONFIG_SCHEMA = cv.All(
    cv.Schema({cv.Optional(CONF_POINT_SLOTS, default=12): cv.int_range(min=0, max=MAX_SLOTS),
               cv.Optional(CONF_SLOT_CURRENT, default=True): cv.boolean,
               cv.Optional(CONF_SLOT_VOLTAGE, default=False): cv.boolean,
               cv.Optional(CONF_SLOT_DEVICES, default=False): cv.boolean,
               cv.Optional(CONF_SLOT_COST, default=False): cv.boolean,
               cv.Optional(CONF_SLOT_ONLINE, default=True): cv.boolean,
               cv.Optional(CONF_SLOTS_DISABLED, default=False): cv.boolean,
               cv.Optional(CONF_CURRENCY, default="EUR"): cv.All(cv.string, cv.Length(min=3, max=3))},
              extra=cv.ALLOW_EXTRA),
    _expand_slots,
    _system_schema,
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(RBgridComponent),
            cv.Optional(CONF_RBGRID_PATH, default=_DEFAULT_ROOT): cv.string,
            cv.Optional(CONF_NVS_PARTITION, default="nvs"): cv.string,
            cv.Optional(CONF_POWER): sensor.sensor_schema(**_POWER),
            cv.Optional(CONF_ENERGY_IN): sensor.sensor_schema(**_ENERGY),
            cv.Optional(CONF_ENERGY_OUT): sensor.sensor_schema(**_ENERGY),
            cv.Optional(CONF_ENERGY_DAY_IN): sensor.sensor_schema(**_ENERGY),
            cv.Optional(CONF_ENERGY_DAY_OUT): sensor.sensor_schema(**_ENERGY),
            cv.Optional(CONF_CURRENCY, default="EUR"): cv.string,
            cv.Optional(CONF_COST_TOTAL): cv.valid,
            cv.Optional(CONF_REVENUE_TOTAL): cv.valid,
            cv.Optional(CONF_COST_DAY): cv.valid,
            cv.Optional(CONF_REVENUE_DAY): cv.valid,
            cv.Optional(CONF_BUY_PRICE): cv.valid,
            cv.Optional(CONF_SELL_PRICE): cv.valid,
            cv.Optional(CONF_PROVIDER_PRICE): cv.valid,
            cv.Optional(CONF_TARIFF_ZONE): text_sensor.text_sensor_schema(),
            cv.Optional(CONF_PRICE_STATE): text_sensor.text_sensor_schema(entity_category=ENTITY_CATEGORY_DIAGNOSTIC),
            cv.Optional(CONF_PRICE_SOURCE): text_sensor.text_sensor_schema(entity_category=ENTITY_CATEGORY_DIAGNOSTIC),
            cv.Optional(CONF_PRICE_VALID_UNTIL): text_sensor.text_sensor_schema(
                device_class="timestamp", entity_category=ENTITY_CATEGORY_DIAGNOSTIC),
            cv.Optional(CONF_MODULES_TOTAL): sensor.sensor_schema(**_COUNT),
            cv.Optional(CONF_MODULES_ONLINE): sensor.sensor_schema(**_COUNT),
            cv.Optional(CONF_NODES_TOTAL): sensor.sensor_schema(**_COUNT),
            cv.Optional(CONF_NODES_ONLINE): sensor.sensor_schema(**_COUNT),
            # problem states for HA and assistants (the events stay the edges): any module / any paired node missing
            cv.Optional(CONF_MODULE_MISSING): binary_sensor.binary_sensor_schema(device_class=DEVICE_CLASS_PROBLEM),
            cv.Optional(CONF_NODE_OFFLINE): binary_sensor.binary_sensor_schema(device_class=DEVICE_CLASS_PROBLEM),
            cv.Optional(CONF_EVENTS, default=True): cv.boolean,
            cv.Optional(CONF_HOMEASSISTANT_TIME_ID): cv.use_id(time_.RealTimeClock),
            cv.Optional(CONF_CONFIG_VERSION): text_sensor.text_sensor_schema(entity_category=ENTITY_CATEGORY_DIAGNOSTIC),
            cv.Optional(CONF_TIME_VALID): binary_sensor.binary_sensor_schema(entity_category=ENTITY_CATEGORY_DIAGNOSTIC),
            cv.Optional(CONF_TARIFF_PLACEHOLDER): binary_sensor.binary_sensor_schema(
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC),
            cv.Optional(CONF_EXTERNAL_PRICE): binary_sensor.binary_sensor_schema(
                entity_category=ENTITY_CATEGORY_DIAGNOSTIC),
            cv.Optional(CONF_SLOTS, default=[]): cv.All(cv.ensure_list(SLOT_SCHEMA), cv.Length(max=MAX_SLOTS)),
        }
    ).extend(cv.COMPONENT_SCHEMA),
    _require_vfs_dir,
)


def _final_validate(config):
    """The core needs a 16 MB flash: its partition table (history, event log, config) is laid out for it."""
    fs = str(fv.full_config.get().get("esp32", {}).get("flash_size", "4MB")).upper()
    if fs != "16MB":
        raise cv.Invalid(f"rbgrid needs a 16 MB flash; set esp32: flash_size: 16MB (now {fs})")
    return config


FINAL_VALIDATE_SCHEMA = _final_validate


async def to_code(config):
    # the hub's own update (ESPHome OTA) stops a node firmware transfer that still uses the passive app slot
    ota.request_ota_state_listeners()
    # RBgrid's partition table, unless the YAML gives its own (`esp32: partitions:` wins): a config adopted from the
    # package then needs no partitions file next to it.
    esp32.add_extra_build_file("partitions.csv", Path(os.path.dirname(os.path.abspath(__file__))) / "partitions_rbgrid.csv")
    root = config[CONF_RBGRID_PATH]
    comps = os.path.join(root, "components")
    for name in ("rbpower", "rbgrid_app", "esp_driver_i2c", "rbbench", "bench_kit"):
        if os.path.isdir(os.path.join(comps, name)):   # the release package carries no bench stubs
            esp32.add_idf_component(name=name, path=os.path.join(comps, name))

    # RBgrid interfaces off: ESPHome owns Wi-Fi, the API, OTA, mDNS and time.
    for key in ("RBGRID_IF_WIFI", "RBGRID_IF_HTTP", "RBGRID_IF_MQTT", "RBGRID_IF_MDNS", "RBGRID_IF_SNTP"):
        esp32.add_idf_sdkconfig_option(f"CONFIG_{key}", False)
    esp32.add_idf_sdkconfig_option("CONFIG_RBGRID_NVS_PARTITION", config[CONF_NVS_PARTITION])
    # The standalone hub's flash layout (partitions_rbgrid.csv): table at 0x10000 and the same bootloader settings, so
    # a standalone hub takes this image over the air and an ESPHome hub boots the standalone bootloader unchanged.
    esp32.add_idf_sdkconfig_option("CONFIG_PARTITION_TABLE_OFFSET", HexInt(0x10000))
    esp32.add_idf_sdkconfig_option("CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE", True)
    esp32.add_idf_sdkconfig_option("CONFIG_BOOTLOADER_RESERVE_RTC_MEM", True)
    esp32.add_idf_sdkconfig_option("CONFIG_BOOTLOADER_CUSTOM_RESERVE_RTC", True)
    esp32.add_idf_sdkconfig_option("CONFIG_BOOTLOADER_CUSTOM_RESERVE_RTC_IN_CRC", True)
    esp32.add_idf_sdkconfig_option("CONFIG_BOOTLOADER_CUSTOM_RESERVE_RTC_SIZE", HexInt(0x1024))
    esp32.add_idf_sdkconfig_option("CONFIG_BOOTLOADER_SKIP_VALIDATE_IN_DEEP_SLEEP", True)
    if config[CONF_NVS_PARTITION] == "nvs":
        # a hub coming from ESPHome 1.2.0 (USB flash) had RBgrid's NVS at 0xA20000: copied over once on the first start
        cg.add_define("RBGRID_IMPORT_OLD_RBNVS")
    # ESPHome 1.2.0 images wrote v3 history under a marker of 4: the core migrates that region on the first start
    esp32.add_idf_sdkconfig_option("CONFIG_RBGRID_STATS_ESPHOME_V3_MARKER", True)
    esp32.add_idf_sdkconfig_option("CONFIG_RBGRID_PANIC_FORENSICS", False)   # ESPHome wraps esp_panic_handler itself
    # rbAmp poll above ESPHome's loopTask (core 1, priority 1): metering cadence never waits for publishing
    esp32.add_idf_sdkconfig_option("CONFIG_RBGRID_POLL_TASK_PRIORITY", 5)
    # PSRAM is required by the core (big tables live there); the `psram:` component turns it on, these are
    # the allocation rules the standalone firmware uses.
    esp32.add_idf_sdkconfig_option("CONFIG_SPIRAM_USE_MALLOC", True)
    esp32.add_idf_sdkconfig_option("CONFIG_SPIRAM_TRY_ALLOCATE_WIFI_LWIP", True)
    esp32.add_idf_sdkconfig_option("CONFIG_SPIRAM_ALLOW_BSS_SEG_EXTERNAL_MEMORY", True)
    esp32.add_idf_sdkconfig_option("CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL", 16384)
    esp32.add_idf_sdkconfig_option("CONFIG_SPIRAM_MALLOC_RESERVE_INTERNAL", 32768)
    esp32.add_idf_sdkconfig_option("CONFIG_ESP_TIMER_TASK_STACK_SIZE", 8192)
    # TLS (price fetch over HTTPS): check certificate validity dates, as the standalone firmware does
    esp32.add_idf_sdkconfig_option("CONFIG_MBEDTLS_HAVE_TIME_DATE", True)
    # TLS buffers in PSRAM: an HTTPS fetch needs ~40 KB that internal RAM often can't give in one block
    esp32.add_idf_sdkconfig_option("CONFIG_MBEDTLS_EXTERNAL_MEM_ALLOC", True)
    # full root bundle, as the standalone firmware: price providers sit behind many different CAs
    esp32.add_idf_sdkconfig_option("CONFIG_MBEDTLS_CERTIFICATE_BUNDLE", True)
    esp32.add_idf_sdkconfig_option("CONFIG_MBEDTLS_CERTIFICATE_BUNDLE_DEFAULT_FULL", True)
    # I2C to the rbAmp modules: ISR keeps working while flash is busy (stats writes), and the driver timeout
    # the core is tuned for
    esp32.add_idf_sdkconfig_option("CONFIG_I2C_ISR_IRAM_SAFE", True)
    esp32.add_idf_sdkconfig_option("CONFIG_RBAMP_I2C_TIMEOUT_MS", 30)

    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    cg.add(var.set_currency(config[CONF_CURRENCY]))
    if CONF_HOMEASSISTANT_TIME_ID in config:
        cg.add_define("RBGRID_HA_TZ")
        cg.add(var.set_ha_time(await cg.get_variable(config[CONF_HOMEASSISTANT_TIME_ID])))
    if config[CONF_EVENTS]:
        cg.add_define("USE_API_HOMEASSISTANT_SERVICES")   # send_homeassistant_action (events to HA)
        cg.add(var.set_events(True))
    for key, setter in ((CONF_POWER, "set_power_sensor"), (CONF_ENERGY_IN, "set_energy_in_sensor"),
                        (CONF_ENERGY_OUT, "set_energy_out_sensor"), (CONF_ENERGY_DAY_IN, "set_energy_day_in_sensor"),
                        (CONF_ENERGY_DAY_OUT, "set_energy_day_out_sensor"), (CONF_COST_TOTAL, "set_cost_total_sensor"),
                        (CONF_REVENUE_TOTAL, "set_revenue_total_sensor"), (CONF_COST_DAY, "set_cost_day_sensor"),
                        (CONF_REVENUE_DAY, "set_revenue_day_sensor"), (CONF_BUY_PRICE, "set_buy_price_sensor"),
                        (CONF_SELL_PRICE, "set_sell_price_sensor"), (CONF_MODULES_TOTAL, "set_modules_total_sensor"),
                        (CONF_MODULES_ONLINE, "set_modules_online_sensor"), (CONF_NODES_TOTAL, "set_nodes_total_sensor"),
                        (CONF_NODES_ONLINE, "set_nodes_online_sensor"),
                        (CONF_PROVIDER_PRICE, "set_provider_price_sensor")):
        if key in config:
            s = await sensor.new_sensor(config[key])
            cg.add(getattr(var, setter)(s))
    for key, setter in ((CONF_TARIFF_ZONE, "set_tariff_zone_sensor"), (CONF_CONFIG_VERSION, "set_config_version_sensor"),
                        (CONF_PRICE_STATE, "set_price_state_sensor"), (CONF_PRICE_SOURCE, "set_price_source_sensor"),
                        (CONF_PRICE_VALID_UNTIL, "set_price_valid_until_sensor")):
        if key in config:
            s = await text_sensor.new_text_sensor(config[key])
            cg.add(getattr(var, setter)(s))
    for key, setter in ((CONF_TIME_VALID, "set_time_valid_sensor"),
                        (CONF_MODULE_MISSING, "set_module_missing_sensor"),
                        (CONF_NODE_OFFLINE, "set_node_offline_sensor"),
                        (CONF_TARIFF_PLACEHOLDER, "set_tariff_placeholder_sensor"),
                        (CONF_EXTERNAL_PRICE, "set_external_price_sensor")):
        if key in config:
            s = await binary_sensor.new_binary_sensor(config[key])
            cg.add(getattr(var, setter)(s))
    for slot in config[CONF_SLOTS]:
        name = await text_sensor.new_text_sensor(slot[CONF_POINT_NAME])
        p = await sensor.new_sensor(slot[CONF_POWER])
        ei = await sensor.new_sensor(slot[CONF_ENERGY_IN])
        eo = await sensor.new_sensor(slot[CONF_ENERGY_OUT])
        cur = await sensor.new_sensor(slot[CONF_CURRENT]) if CONF_CURRENT in slot else cg.nullptr
        volt = await sensor.new_sensor(slot[CONF_VOLTAGE]) if CONF_VOLTAGE in slot else cg.nullptr
        cost = await sensor.new_sensor(slot[CONF_COST]) if CONF_COST in slot else cg.nullptr
        cg.add(var.add_slot(name, p, ei, eo, cur, volt, cost))
        if CONF_ONLINE in slot:
            cg.add(var.set_last_slot_online(await binary_sensor.new_binary_sensor(slot[CONF_ONLINE])))
