"""Turns entities.yaml into ESPHome's schemas and C++. One row there is one entity."""

from collections.abc import Awaitable, Callable
from importlib import import_module
from pathlib import Path
from typing import Any

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.const import CONF_DEVICE_ID, CONF_DISABLED_BY_DEFAULT, CONF_ID, CONF_NAME
from esphome.core import CORE
from esphome.cpp_generator import MockObj, RawExpression
from esphome.types import ConfigType
import yaml

from . import (
    CONF_MAX_CHARGING_CURRENT,
    CONF_TESLA_BLE_ID,
    DOMAIN,
    PLATFORMS,
    TeslaBLE,
    find_car,
    id_name,
    shares_a_device,
    state_category,
    tesla_ble_ns,
)

NS = "esphome::tesla_ble"
CONF_CHARGE_CURRENT_REQUEST = "charge_current_request"

# What the errors call each of a row's commands
COMMAND_NAMES = {
    "button": ["{}"],
    "switch": ["{} on", "{} off"],
    "cover": ["{} open", "{} close"],
    "lock": ["Lock", "Unlock"],
}
READ_ONLY = ("sensor", "binary_sensor", "text_sensor")
# The keys of a row that don't belong to the platform's schema
OWN_KEYS = {
    "name", "state", "get", "convert", "enum", "texts", "keep", "commands", "body", "options", "min", "max", "step",
    "hub", "disabled",
}  # fmt: skip

ENTITIES: dict[str, dict[str, dict[str, Any]]] = yaml.safe_load(
    Path(__file__).with_name("entities.yaml").read_text(encoding="utf-8")
)
MODULES = {platform: import_module(f"esphome.components.{platform}") for platform in PLATFORMS}


def _schema(platform: str, row: dict[str, Any]) -> cv.Schema:
    module = MODULES[platform]
    options = {option: value for option, value in row.items() if option not in OWN_KEYS}
    if "kind" in options:
        options["kind"] = getattr(module, options["kind"])
    if platform == "switch":
        if "hub" in row:
            options |= {"block_inverted": True, "default_restore_mode": "ALWAYS_OFF"}
        else:  # the state comes from the car, so there is nothing to restore
            options |= {"block_inverted": True, "default_restore_mode": "DISABLED"}
    classes = []
    if platform not in READ_ONLY:
        base = platform.capitalize()
        bases = [getattr(module, base)]
        if platform == "switch" and "hub" in row:
            bases.append(cg.Component)
        classes = [tesla_ble_ns.class_(f"Tesla{'Hub' if 'hub' in row else ''}{base}", *bases)]
    schema = getattr(module, f"{platform}_schema")(*classes, **options)
    if "disabled" in row:
        schema = schema.extend({cv.Optional(CONF_DISABLED_BY_DEFAULT, default=True): cv.boolean})
    return schema


def poll_group(platform: str, row: dict[str, Any]) -> str | None:
    """The group that this entity shows, if any. Only the groups that the config uses are polled."""
    source = "climate_state" if platform == "climate" else row.get("state", "").partition(".")[0]
    return source.removesuffix("_state") or None


SCHEMAS = {
    platform: {key: _schema(platform, row) for key, row in rows.items()} for platform, rows in ENTITIES.items()
}

DEBUG_ENTITIES: dict[str, dict[str, dict[str, Any]]] = {
    "binary_sensor": {
        "debug_streaming_active": {
            "name": "Streaming active",
            "hub": "set_debug_streaming_active_binary_sensor",
            "icon": "mdi:broadcast",
            "entity_category": "diagnostic",
        },
    },
    "sensor": {
        "debug_stream_pushes": {
            "name": "Stream pushes",
            "hub": "set_debug_stream_pushes_sensor",
            "state_class": "total_increasing",
            "accuracy_decimals": 0,
            "icon": "mdi:counter",
            "entity_category": "diagnostic",
        },
        "debug_stream_errors": {
            "name": "Stream errors",
            "hub": "set_debug_stream_errors_sensor",
            "state_class": "total_increasing",
            "accuracy_decimals": 0,
            "icon": "mdi:alert-circle-outline",
            "entity_category": "diagnostic",
        },
        "debug_ble_reconnects": {
            "name": "BLE reconnects",
            "hub": "set_debug_ble_reconnects_sensor",
            "state_class": "total_increasing",
            "accuracy_decimals": 0,
            "icon": "mdi:bluetooth-connect",
            "entity_category": "diagnostic",
        },
        "debug_dropped_packets": {
            "name": "Dropped packets",
            "hub": "set_debug_dropped_packets_sensor",
            "state_class": "total_increasing",
            "accuracy_decimals": 0,
            "icon": "mdi:package-variant-remove",
            "entity_category": "diagnostic",
        },
        "debug_passive_counter": {
            "name": "Passive counter",
            "hub": "set_debug_passive_counter_sensor",
            "accuracy_decimals": 0,
            "icon": "mdi:key-wireless",
            "entity_category": "diagnostic",
        },
        "debug_worker_stack_free": {
            "name": "Worker stack free",
            "hub": "set_debug_worker_stack_free_sensor",
            "unit_of_measurement": "B",
            "state_class": "measurement",
            "accuracy_decimals": 0,
            "icon": "mdi:memory",
            "entity_category": "diagnostic",
        },
    },
    "text_sensor": {
        "debug_last_event": {
            "name": "Last event",
            "hub": "set_debug_last_event_text_sensor",
            "icon": "mdi:timeline-text-outline",
            "entity_category": "diagnostic",
        },
        "debug_last_error": {
            "name": "Last error",
            "hub": "set_debug_last_error_text_sensor",
            "icon": "mdi:alert-outline",
            "entity_category": "diagnostic",
        },
        "debug_stream_status": {
            "name": "Stream status",
            "hub": "set_debug_stream_status_text_sensor",
            "icon": "mdi:information-outline",
            "entity_category": "diagnostic",
        },
    },
}

DEBUG_SCHEMAS = {
    platform: {key: _schema(platform, row) for key, row in rows.items()} for platform, rows in DEBUG_ENTITIES.items()
}


def _run(call: str, parameters: str = "") -> str:
    """C++ that calls a method of the library's Vehicle, with its arguments as C++, or a ::function of our own."""
    if call.startswith("::"):
        return NS + call
    method, _, arguments = call.partition("(")
    arguments = f", {arguments.removesuffix(')')}" if arguments else ""
    return f"[]({NS}::Vehicle &v, const {NS}::Context &ctx{parameters}) {{ return v.{method}(ctx{arguments}); }}"


def _command(name: str, call: str | None, body: bool, group: str | None) -> RawExpression:
    target = "BODY" if body else "INFOTAINMENT"
    changes = f", {state_category(group)}" if group not in (None, "body") else ""  # the body is always read first
    run = _run(call) if call else "nullptr"  # a cover that can't be closed remotely
    return RawExpression(f'{NS}::Command{{"{name}", {NS}::Target::{target}, {run}{changes}}}')


def _convert(row: dict[str, Any]) -> str:
    if "texts" not in row:
        return row.get("convert", "x")
    texts = row["texts"] if isinstance(row["texts"], dict) else {text: text for text in row["texts"]}
    cases = "".join(
        f'x == {row["enum"].replace("*", value)} ? std::optional<std::string>("{text}") : '
        for value, text in texts.items()
    )
    return f"{cases}std::nullopt"


def _listen(hub: MockObj, source: str, code: str) -> None:
    """Generates a listener that runs when this part of the car's state arrives as ``data``."""
    data = "BodyStatus" if source == "body" else "VehicleData"
    listener = RawExpression(f"[](const {NS}::{data} *data) {{ {code}; }}")
    if source == "body":
        cg.add(hub.add_body_listener(listener))
    else:
        cg.add(hub.add_data_listener(state_category(source.removesuffix("_state")), listener))


def _listen_state(hub: MockObj, var: MockObj, row: dict[str, Any]) -> None:
    source, _, field = row["state"].partition(".")
    parent, _, leaf = row["state"].removesuffix(".type").rpartition(".")
    if "get" in row:
        get = row["get"]
    elif source == "body":
        get = f"std::optional(s.{field})"
    elif field.endswith(".type"):
        get = f"TESLA_BLE_TYPE(s.{parent}, {leaf})"
    else:
        get = f"TESLA_BLE_FIELD(s.{parent}, {leaf})"
    _listen(
        hub,
        source,
        f"{'if (data != nullptr) ' if row.get('keep') else ''}{NS}::update({var}, data, "
        f"[](const auto &s) {{ return {get}; }}, [](auto x) {{ return {_convert(row)}; }})",
    )


def entity_name(platform: str, key: str) -> str:
    return ENTITIES[platform][key].get("name", key.replace("_", " ").capitalize())


async def _create(platform: str, hub: MockObj, key: str, row: dict[str, Any], config: ConfigType) -> None:
    args = [] if platform in READ_ONLY else [hub]
    options = {}
    name = entity_name(platform, key)  # in the log and in on_error
    if platform == "number":
        args += [name, RawExpression(_run(row["commands"][0], ", float x")), state_category(poll_group(platform, row))]
        options = {"min_value": row["min"], "max_value": row["max"], "step": row.get("step", 1)}
    elif platform == "select":
        args += [name, RawExpression(_run(row["commands"][0], ", size_t x")), state_category(poll_group(platform, row))]
        options = {"options": row["options"], "fixed_options": True}
    elif platform in ("button", "switch") and "hub" in row:
        args.append(RawExpression(f"&{TeslaBLE}::{row['hub']}"))
    elif platform in COMMAND_NAMES:
        for action, call in zip(COMMAND_NAMES[platform], row["commands"], strict=True):
            args.append(_command(action.format(name), call, row.get("body", False), poll_group(platform, row)))
    var = await getattr(MODULES[platform], f"new_{platform}")(config, *args, **options)
    if platform == "switch" and "hub" in row:
        await cg.register_component(var, config)

    if "state" in row:
        _listen_state(hub, var, row)
    elif platform in READ_ONLY:
        cg.add(getattr(hub, row["hub"])(var))
    elif platform == "climate":
        _listen(hub, "climate_state", f"{var}->set_climate_state(data)")
    if key == CONF_CHARGE_CURRENT_REQUEST:
        current_max = "TESLA_BLE_FIELD(data->charge_state, charge_current_request_max)"
        _listen(hub, "charge_state", f"{var}->set_car_max(data == nullptr ? std::nullopt : {current_max})")


def with_defaults(
    platform: str, key: str, config: ConfigType | None, car_id: str | None, name: str | None = None
) -> ConfigType:
    """Fills in the name and the device. Several cars are told apart by their device, or else by their id."""
    car, _ = find_car(car_id)
    config = {} if config is None else config.copy()
    device = car.get(CONF_DEVICE_ID)
    if device is not None:
        config.setdefault(CONF_DEVICE_ID, id_name(device))
    if CONF_NAME not in config and CONF_ID not in config:
        prefix = f"{car_id.replace('_', ' ').title()} " if device is None and shares_a_device() and car_id else ""
        config[CONF_NAME] = prefix + (name or entity_name(platform, key))
    return config


def debug_entities_config(car_id: str | None) -> dict[str, dict[str, ConfigType]]:
    return {
        platform: {
            key: schema(with_defaults(platform, key, None, car_id, DEBUG_ENTITIES[platform][key]["name"]))
            for key, schema in schemas.items()
        }
        for platform, schemas in DEBUG_SCHEMAS.items()
    }


async def debug_entities_to_code(hub: MockObj, entities_by_platform: dict[str, dict[str, ConfigType]]) -> None:
    for platform, entities in entities_by_platform.items():
        for key, entity_config in entities.items():
            var = await getattr(MODULES[platform], f"new_{platform}")(entity_config)
            cg.add(getattr(hub, DEBUG_ENTITIES[platform][key]["hub"])(var))


def platform_schema(platform: str) -> Callable[[ConfigType], ConfigType]:
    """For entities that the user lists. The hub creates the others."""
    schemas = SCHEMAS[platform]
    return cv.All(
        lambda config: {
            key: with_defaults(platform, key, value, id_name(config.get(CONF_TESLA_BLE_ID)))
            if key in schemas
            else value
            for key, value in config.items()
        },
        cv.Schema(
            {
                cv.GenerateID(CONF_TESLA_BLE_ID): cv.use_id(TeslaBLE),
                **{cv.Optional(key): schema for key, schema in schemas.items()},
            }
        ),
    )


def platform_to_code(platform: str) -> Callable[[ConfigType], Awaitable[None]]:
    async def to_code(config: ConfigType) -> None:
        hub = await cg.get_variable(config[CONF_TESLA_BLE_ID])
        car = next(car for car in CORE.config[DOMAIN] if car[CONF_ID].id == config[CONF_TESLA_BLE_ID].id)
        for key, row in ENTITIES[platform].items():
            if (entity_config := config.get(key)) is not None:
                if key == CONF_CHARGE_CURRENT_REQUEST:
                    row = row | {"max": car[CONF_MAX_CHARGING_CURRENT]}
                await _create(platform, hub, key, row, entity_config)

    return to_code
