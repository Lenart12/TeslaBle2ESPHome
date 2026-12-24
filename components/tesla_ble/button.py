from .entities import platform_schema, platform_to_code

DEPENDENCIES = ["tesla_ble"]
CONFIG_SCHEMA = platform_schema("button")
to_code = platform_to_code("button")
