from collections.abc import Callable
import hashlib
from pathlib import Path
import re
from typing import Any

from esphome import automation
import esphome.codegen as cg
from esphome.components import esp32, esp32_ble, esp32_ble_client, esp32_ble_tracker
from esphome.components.const import CONF_ROLE
import esphome.config_validation as cv
from esphome.const import (
    CONF_DEVICE_ID,
    CONF_ID,
    CONF_INTERNAL,
    CONF_ON_CONNECT,
    CONF_ON_DISCONNECT,
    CONF_ON_ERROR,
    CONF_PLATFORM,
    CONF_UPDATE_INTERVAL,
)
from esphome.core import CORE, ID
import esphome.final_validate as fv
from esphome.types import ConfigType

DOMAIN = "tesla_ble"
CODEOWNERS = ["@Lenart12"]
DEPENDENCIES = ["esp32"]
MULTI_CONF = True

CONF_TESLA_BLE_ID = "tesla_ble_id"
CONF_CLIENT_ID = "client_id"
CONF_VIN = "vin"
CONF_CHARGING_UPDATE_INTERVAL = "charging_update_interval"
CONF_FAST_POLL_TIME = "fast_poll_time"
CONF_POLLING = "polling"
CONF_FAST = "fast"
CONF_UNKNOWN_WHILE_ASLEEP = "unknown_while_asleep"
CONF_STREAMING = "streaming"
CONF_DEBUG = "debug"
CONF_MAX_CHARGING_CURRENT = "max_charging_current"
CONF_ENTITIES = "entities"
CONF_DEBUG_ENTITIES = "debug_entities"

PLATFORMS = [
    "binary_sensor",
    "button",
    "climate",
    "cover",
    "lock",
    "number",
    "select",
    "sensor",
    "switch",
    "text_sensor",
]


def _cars(config: ConfigType | list[ConfigType] | None) -> list[ConfigType]:
    return config if isinstance(config, list) else [config or {}]


def id_name(value: ID | str | None) -> str | None:
    return value.id if isinstance(value, ID) else value


def find_car(car_id: str | None) -> tuple[ConfigType, bool]:
    """The configuration of a car as the user wrote it, and whether there are several."""
    cars = _cars(CORE.raw_config.get(DOMAIN))
    if len(cars) == 1:
        return cars[0] or {}, False
    return next((car for car in cars if id_name(car.get(CONF_ID)) == car_id), {}), True


def shares_a_device() -> bool:
    """Whether several cars have no device of their own, so that their entities need different names."""
    return sum(not (car or {}).get(CONF_DEVICE_ID) for car in _cars(CORE.raw_config.get(DOMAIN))) > 1


def AUTO_LOAD(config: ConfigType | list[ConfigType] | None) -> list[str]:
    cars = _cars(config)
    everything = any(not car.get(CONF_INTERNAL) for car in cars)
    debug = any(car.get(CONF_DEBUG) for car in cars)
    extra = PLATFORMS if everything else (["binary_sensor", "sensor", "text_sensor"] if debug else [])
    return ["esp32_ble_client", "esp32_ble_tracker", *extra]


tesla_ble_ns = cg.esphome_ns.namespace("tesla_ble")
TeslaBLE = tesla_ble_ns.class_("TeslaBLE", cg.Component)
TeslaBLEClient = tesla_ble_ns.class_("TeslaBLEClient", esp32_ble_client.BLEClientBase)

ROLES = {
    "owner": cg.RawExpression("Keys_Role_ROLE_OWNER"),
    "driver": cg.RawExpression("Keys_Role_ROLE_DRIVER"),
    "charging_manager": cg.RawExpression("Keys_Role_ROLE_CHARGING_MANAGER"),
}


def validate_vin(value: str) -> str:
    value = cv.string_strict(value).strip().upper()
    if not re.fullmatch(r"[A-HJ-NPR-Z0-9]{17}", value):
        raise cv.Invalid("A VIN has 17 letters and digits, and never I, O or Q")
    return value


poll_interval = cv.All(
    cv.positive_time_period_milliseconds,
    cv.Range(min=cv.TimePeriod(seconds=1), max=cv.TimePeriod(hours=24)),
)

NEVER = "never"
BODY = "body"
CHARGE = "charge"
# The parts of the car's state, which are read one by one. For each, its interval, or None for the car's update_interval,
# or never if it is off by default, and whether it takes part in fast polling. The names are the library's, except for
# the body, which another computer in the car reports.
POLL_GROUPS = {
    BODY: (None, True),
    CHARGE: (None, True),
    "climate": (None, True),
    "drive": (None, True),
    "tire_pressure": ("30min", False),
    "closures": (NEVER, True),
    "software_update": (NEVER, False),
    "location": (NEVER, False),
    "media": (NEVER, True),
    "media_detail": (NEVER, True),
    "charge_schedule": (NEVER, False),
    "preconditioning_schedule": (NEVER, False),
    "parental_controls": (NEVER, False),
}


def _group_schema(group: str) -> Callable[[Any], Any]:
    """Accepts `never`, an interval, a block with the details, or nothing for the defaults."""
    interval, fast = POLL_GROUPS[group]
    if interval in (None, NEVER):
        interval = cv.UNDEFINED  # the car's, once the group is on
    schema = cv.Schema(
        {
            cv.Optional(CONF_UPDATE_INTERVAL, default=interval): poll_interval,
            cv.Optional(CONF_CHARGING_UPDATE_INTERVAL): poll_interval,
            cv.Optional(CONF_FAST, default=fast): cv.boolean,
        }
    )

    def validate(value: Any) -> Any:
        if value == NEVER:
            if group == BODY:
                raise cv.Invalid("The body is always read, because it tells whether the car is awake")
            return value
        if value is None:
            value = {}
        return schema(value if isinstance(value, dict) else {CONF_UPDATE_INTERVAL: value})

    return validate


def _is_listed(car: ConfigType, platform: str, key: str) -> bool:
    """Whether the user configured this entity by hand."""
    entries = CORE.raw_config.get(platform) or []
    for entry in entries if isinstance(entries, list) else [entries]:
        if entry.get(CONF_PLATFORM) == DOMAIN and key in entry:
            hub = id_name(entry.get(CONF_TESLA_BLE_ID))
            if hub is None or hub == car[CONF_ID].id:
                return True
    return False


def _resolve_polling(config: ConfigType) -> ConfigType:
    """Fills in the intervals of every group, and leaves out those that are never read."""
    interval = config.pop(CONF_UPDATE_INTERVAL)
    charging_interval = config.pop(CONF_CHARGING_UPDATE_INTERVAL, None)
    groups = config[CONF_POLLING]
    if groups[CHARGE] == NEVER:
        paths = [[]] if charging_interval is not None else []
        paths += [[CONF_POLLING, name] for name, group in groups.items() if group != NEVER and CONF_CHARGING_UPDATE_INTERVAL in group]
        if paths:
            raise cv.Invalid(
                "Without the group 'charge', nothing tells whether the car is charging",
                path=[*paths[0], CONF_CHARGING_UPDATE_INTERVAL],
            )
    config[CONF_POLLING] = {
        name: {
            CONF_UPDATE_INTERVAL: group.get(CONF_UPDATE_INTERVAL, interval),
            # A group with an interval of its own keeps it while the car charges
            CONF_CHARGING_UPDATE_INTERVAL: group.get(CONF_CHARGING_UPDATE_INTERVAL)
            or group.get(CONF_UPDATE_INTERVAL)
            or charging_interval
            or poll_interval("20s"),
            CONF_FAST: group[CONF_FAST],
        }
        for name, group in groups.items()
        if group != NEVER
    }
    return config


def _add_entities(config: ConfigType) -> ConfigType:
    """Adds every entity that the user didn't configure, unless the car is internal."""
    from .entities import ENTITIES, SCHEMAS, debug_entities_config, poll_group, with_defaults

    never = {
        (platform, key): group
        for platform, rows in ENTITIES.items()
        for key, row in rows.items()
        if (group := poll_group(platform, row)) is not None and group not in config[CONF_POLLING]
    }
    for (platform, key), group in never.items():
        if _is_listed(config, platform, key):
            raise cv.Invalid(
                f"The {platform} '{key}' needs the group '{group}', which is never read. Give it an interval under '{CONF_POLLING}'",
                path=[CONF_POLLING, group],
            )
    car_id = config[CONF_ID].id
    if car_id is None and find_car(car_id)[1]:
        raise cv.Invalid("With several cars, each one needs an id")
    if config[CONF_DEBUG]:
        config[CONF_DEBUG_ENTITIES] = debug_entities_config(car_id)
    if config[CONF_INTERNAL]:
        return config

    config[CONF_ENTITIES] = {
        platform: {
            key: schema(with_defaults(platform, key, None, car_id))
            for key, schema in SCHEMAS[platform].items()
            if (platform, key) not in never and not _is_listed(config, platform, key)
        }
        for platform in PLATFORMS
    }
    return config


CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(TeslaBLE),
            cv.GenerateID(CONF_CLIENT_ID): cv.declare_id(TeslaBLEClient),
            cv.Required(CONF_VIN): cv.sensitive(validate_vin),
            # Creates no entities by itself, only those that the user lists
            cv.Optional(CONF_INTERNAL, default=False): cv.boolean,
            # For all entities of this car that the user doesn't list
            cv.Optional(CONF_DEVICE_ID): cv.sub_device_id,
            cv.Optional(CONF_ROLE, default="driver"): cv.enum(ROLES, lower=True),
            cv.Optional(CONF_UPDATE_INTERVAL, default="90s"): poll_interval,
            cv.Optional(CONF_CHARGING_UPDATE_INTERVAL): poll_interval,  # 20s
            cv.Optional(CONF_FAST_POLL_TIME, default="60s"): cv.positive_time_period_milliseconds,
            cv.Optional(CONF_POLLING, default={}): cv.Schema(
                {
                    cv.Optional(group, default=NEVER if interval == NEVER else {}): _group_schema(group)
                    for group, (interval, _) in POLL_GROUPS.items()
                }
            ),
            cv.Optional(CONF_UNKNOWN_WHILE_ASLEEP, default=False): cv.boolean,
            cv.Optional(CONF_STREAMING, default=True): cv.boolean,
            cv.Optional(CONF_DEBUG, default=False): cv.boolean,
            # Where the slider ends, in A. The most that any Tesla has charged with is 80
            cv.Optional(CONF_MAX_CHARGING_CURRENT, default=48): cv.int_range(5, 80),
            # Fires once the car has answered over a secure session, not on the bare BLE link
            cv.Optional(CONF_ON_CONNECT): automation.validate_automation({}),
            cv.Optional(CONF_ON_DISCONNECT): automation.validate_automation({}),
            cv.Optional(CONF_ON_ERROR): automation.validate_automation({}),
        }
    )
    .extend(cv.COMPONENT_SCHEMA)
    .extend(esp32_ble_tracker.ESP_BLE_DEVICE_SCHEMA),
    esp32_ble.consume_connection_slots(1, DOMAIN),
    _resolve_polling,
    _add_entities,
)


_CALLBACK_AUTOMATIONS = (
    automation.CallbackAutomation(CONF_ON_CONNECT, "add_on_connect_callback"),
    automation.CallbackAutomation(CONF_ON_DISCONNECT, "add_on_disconnect_callback"),
    automation.CallbackAutomation(
        CONF_ON_ERROR, "add_on_error_callback", [(cg.std_string, "x")]
    ),
)


def _final_validate(config: ConfigType) -> ConfigType:
    # Ids become global C++ variables, and the library's namespace has this name
    if any(id_.id == "tesla" for id_, _ in fv.full_config.get().declare_ids):
        raise cv.Invalid("The id 'tesla' is taken by the library, so choose another one")
    vins = [entry[CONF_VIN] for entry in fv.full_config.get()[DOMAIN]]
    if vins.count(config[CONF_VIN]) > 1:
        raise cv.Invalid("Each VIN can only be configured once", path=[CONF_VIN])
    return config


FINAL_VALIDATE_SCHEMA = _final_validate


def state_category(group: str) -> cg.RawExpression:
    return cg.RawExpression(f"esphome::tesla_ble::StateCategory::{group.title().replace('_', '')}")


def local_name(vin: str) -> str:
    """The Bluetooth name that a car advertises."""
    return f"S{hashlib.sha1(vin.encode()).hexdigest()[:16]}C"


async def to_code(config: ConfigType) -> None:
    for library in ("vehicle-command", "car_worker"):
        esp32.add_idf_component(name=library, path=str(Path(__file__).parents[2] / "lib" / library))
    esp32.require_mbedtls_ecp()
    # Several workers use the crypto library at once, and without this they corrupt each other's keys
    esp32.add_idf_sdkconfig_option("CONFIG_MBEDTLS_THREADING_C", True)
    esp32.add_idf_sdkconfig_option("CONFIG_MBEDTLS_THREADING_PTHREAD", True)

    client = cg.new_Pvariable(config[CONF_CLIENT_ID])
    cg.add(client.set_local_name(local_name(config[CONF_VIN])))
    await cg.register_component(client, {})
    await esp32_ble_tracker.register_client(client, config)

    var = cg.new_Pvariable(config[CONF_ID], config[CONF_VIN], client)
    await cg.register_component(var, config)
    cg.add(var.set_role(config[CONF_ROLE]))
    cg.add(var.set_fast_poll_time(config[CONF_FAST_POLL_TIME]))
    cg.add(var.set_unknown_while_asleep(config[CONF_UNKNOWN_WHILE_ASLEEP]))
    cg.add(var.set_streaming(config[CONF_STREAMING]))
    for name, group in config[CONF_POLLING].items():
        settings = (group[CONF_UPDATE_INTERVAL], group[CONF_CHARGING_UPDATE_INTERVAL], group[CONF_FAST])
        if name == BODY:
            cg.add(var.set_body_polling(*settings))
        else:
            cg.add(var.set_polling(state_category(name), *settings))
    await automation.build_callback_automations(var, config, _CALLBACK_AUTOMATIONS)

    from .entities import debug_entities_to_code, platform_to_code

    for platform, entities in config.get(CONF_ENTITIES, {}).items():
        await platform_to_code(platform)({CONF_TESLA_BLE_ID: config[CONF_ID], **entities})
    if config[CONF_DEBUG]:
        cg.add_define("USE_TESLA_BLE_DEBUG")
        cg.add_build_flag("-DUSE_TESLA_BLE_DEBUG")
        await debug_entities_to_code(var, config.get(CONF_DEBUG_ENTITIES, {}))
