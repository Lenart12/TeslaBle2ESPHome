# Tesla BLE to ESPHome

[![CI](https://github.com/Lenart12/TeslaBle2ESPHome/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/Lenart12/TeslaBle2ESPHome/actions/workflows/ci.yml)
[![Version](https://img.shields.io/github/v/release/Lenart12/TeslaBle2ESPHome?label=version)](https://github.com/Lenart12/TeslaBle2ESPHome/releases/latest)
[![vehicle-command](https://img.shields.io/badge/dynamic/regex?url=https%3A%2F%2Fraw.githubusercontent.com%2FLenart12%2FTeslaBle2ESPHome%2Fmain%2Flib%2Fvehicle-command%2FUPSTREAM&search=vehicle-command%20%28%5B0-9a-f%5D%7B7%7D%29&replace=%241&label=vehicle-command&color=blue)](https://github.com/teslamotors/vehicle-command)
[![ESPHome 2026.12 or newer](https://img.shields.io/badge/ESPHome-2026.12%2B-blue)](https://esphome.io)
[![License: GPLv3](https://img.shields.io/badge/license-GPLv3-blue)](LICENSE)

The `tesla_ble` component lets you see and control your Tesla from Home Assistant over Bluetooth. It talks to the car
directly, so it needs no internet connection, Tesla account or subscription.

You need an ESP32, ESP32-S3, ESP32-C3 or ESP32-C6 board within Bluetooth range of where you park, and ESPHome 2026.12
or newer. The car needs software 2024.38 or newer, because older versions don't encrypt their replies.

```yaml
# Example configuration entry
external_components:
  - source: github://Lenart12/TeslaBle2ESPHome

esp32:
  variant: esp32s3
  framework:
    type: esp-idf

tesla_ble:
  vin: 5YJ30123456789ABC
```

That's all you need. The car's sensors and controls show up in Home Assistant by themselves. See
[`example.yaml`](example.yaml) for a complete configuration.

<p>
  <img src="docs/sensors-1.png" alt="Sensors in Home Assistant, from battery heater to front driver door" align="top" width="32%">
  <img src="docs/sensors-2.png" alt="Sensors in Home Assistant, from front left tire pressure to user present" align="top" width="32%">
  <img src="docs/controls.png" alt="Controls in Home Assistant" align="top" width="32%">
</p>

[`ENTITIES.md`](ENTITIES.md) lists all of them.

## Pairing with your car

The car has to accept the ESP32 as a key once:

1. Sit in the car with one of your key cards.
2. Press the **Pair** button in Home Assistant.
3. Tap the key card on the card reader.
4. Confirm the new key on the car's screen. **Connection status** then turns on.

To remove the key again, delete it on the car's screen under **Controls > Locks**.

The ESP32 also remembers the car, and ignores anything else that uses its Bluetooth name. If the car's computer is
replaced, pair again.

Updates keep the key. A new or erased board creates a new one, so pair it and delete the old key. If the log says
`invalid private key`, erase the board and pair again.

> [!NOTE]
> The key is stored on the ESP32, so anyone who takes the board could use it to control your car. If you only want to
> manage charging, set `role: charging_manager` before pairing.

## Configuration variables

- **vin** (**Required**, string): The car's 17-character VIN. You can find it in the Tesla app or on the car's screen.
- **id** (*Optional*, [ID](https://esphome.io/guides/configuration-types/#id)): The ID of this car. Required if you have
  several cars.
- **internal** (*Optional*, boolean): Set to `true` to only create the entities that you list yourself. See
  [Choosing your own entities](#choosing-your-own-entities). Defaults to `false`.
- **device_id** (*Optional*, [ID](https://esphome.io/guides/configuration-types/#id)): Shows the car as its own device in
  Home Assistant. See [Several cars](#several-cars).
- **role** (*Optional*, string): What the key may do. One of `driver`, `charging_manager` or `owner`. Pair again after
  changing it. Defaults to `driver`.
- **update_interval** (*Optional*, [Time](https://esphome.io/guides/configuration-types/#time)): How often to check the
  car. Defaults to `90s`.
- **charging_update_interval** (*Optional*, [Time](https://esphome.io/guides/configuration-types/#time)): How often to
  check the car while it charges. Defaults to `20s`.
- **fast_poll_time** (*Optional*, [Time](https://esphome.io/guides/configuration-types/#time)): How long to check every
  second after the car arrives, wakes up or gets a command. Defaults to `60s`.
- **polling** (*Optional*): Other settings for some parts of the car's state. See [Polling](#polling).
- **unknown_while_asleep** (*Optional*, boolean): Whether values that aren't checked while the car sleeps become unknown,
  like when it is away. See [Good to know](#good-to-know). Defaults to `false`.
- **streaming** (*Optional*, boolean): Whether the car sends changes right away while it is in use. See
  [Streaming](#streaming). Defaults to `true`.
- **max_charging_current** (*Optional*, int): Where the charging current slider ends, from `5` to `80` A. See
  [Charging current](#charging-current). Defaults to `48`.

Automations:

- **on_connect** (*Optional*, [Automation](https://esphome.io/automations/)): An automation to perform when the car
  arrives, and when the ESP32 restarts next to it.
- **on_disconnect** (*Optional*, [Automation](https://esphome.io/automations/)): An automation to perform when the car
  leaves.
- **on_error** (*Optional*, [Automation](https://esphome.io/automations/)): An automation to perform when something goes
  wrong: for every command that fails, and once for a connection problem. The message is available as `x`. See
  [Errors](#errors).

## Polling

The car's state comes in groups, and each one is read with a request of its own. Under `polling`, you can change how
often a group is read, or turn it on or off:

```yaml
tesla_ble:
  vin: 5YJ30123456789ABC
  update_interval: 90s
  polling:
    charge:
      update_interval: 60s
      charging_update_interval: 10s
    tire_pressure: never
    location: 5min
    media:
```

- **update_interval** (*Optional*, [Time](https://esphome.io/guides/configuration-types/#time)): How often to read this
  group. If you set it, it also counts while the car charges.
- **charging_update_interval** (*Optional*, [Time](https://esphome.io/guides/configuration-types/#time)): How often to
  read it while the car charges.
- **fast** (*Optional*, boolean): Whether to read it every second during `fast_poll_time`.

An interval instead of the block, like for `location`, only sets `update_interval`. With `never`, the group isn't
read, and the entities that show it aren't created, including switches, sliders and the climate control.

These are the groups and their defaults. [ENTITIES.md](ENTITIES.md) lists the entities in each group:

| Group | Contains | Interval | Fast |
|---|---|---|---|
| `body` | Doors, trunks, charge port, locks, sleep, user present | The car's | Yes |
| `charge` | Battery, range, charging | The car's | Yes |
| `climate` | Temperatures, heaters, defrost, Cabin Overheat Protection | The car's | Yes |
| `drive` | Gear, odometer, navigation | The car's | Yes |
| `tire_pressure` | Tire pressures and warnings | 30 min | No |
| `closures` | Windows, Sentry Mode, Valet Mode | `never` | Yes |
| `software_update` | Version, status and progress | `never` | No |
| `location` | Position, place name, Homelink | `never` | No |
| `media` | Title, artist, source, volume | `never` | Yes |
| `media_detail` | Album, station, length, Bluetooth device | `never` | Yes |
| `charge_schedule` | Charging schedules | `never` | No |
| `preconditioning_schedule` | Preconditioning schedules | `never` | No |
| `parental_controls` | Parental controls | `never` | No |

- The last eight are off by default. Give them an interval to turn them on. `5min` is enough for most of them. With
  nothing after the name, like `media:`, they use the car's intervals.
- Groups without any entities are never read.
- `body` can't be `never`, because it tells whether the car is awake. It is also read along with every other group.
- Without `charge`, nothing tells whether the car is charging, so `charging_update_interval` can't be used.
- If you turn on `location`, Home Assistant records where your car has been.

## Streaming

While the car is in use, it sends changes by itself, so they show up within a second or two instead of at the next check.
This is on by default. To turn it off:

```yaml
tesla_ble:
  vin: 5YJ30123456789ABC
  streaming: false
```

The car streams:

- while it charges or drives, while the climate control is on, and while someone is inside
- while a door or trunk is open
- for 5 minutes after it wakes up, is locked or unlocked, someone gets in or out, or a door, a trunk or the charge port
  opens or closes
- during `fast_poll_time`

After that it stops, so that the car can fall asleep. A door or trunk that stays open keeps the car awake.

- These [groups](#polling) can be streamed, if they are on: `charge`, `climate`, `drive`, `closures`, `location`,
  `charge_schedule` and `preconditioning_schedule`. The others are checked at their intervals.
- Streaming adds more history to Home Assistant, above all while the car charges, or if `location` is on. Turn it off if
  that is too much.

## Choosing your own entities

To rename or change a single entity, list it. The others are still created for you:

```yaml
sensor:
  - platform: tesla_ble
    battery_range:
      name: Range
```

To only get the entities that you list, set `internal: true`:

```yaml
tesla_ble:
  vin: 5YJ30123456789ABC
  internal: true

sensor:
  - platform: tesla_ble
    usable_battery_level:
    battery_range:
```

[ENTITIES.md](ENTITIES.md) lists all of them. They are optional, and accept the usual options of their platform, such as
`name` and `icon`.

## Charging current

The slider goes up to 48 A. The component never asks for more current than the car last allowed, so a higher request is
lowered to **Maximum charging current**. You can also set your own maximum:

```yaml
tesla_ble:
  vin: 5YJ30123456789ABC
  max_charging_current: 16
```

> [!WARNING]
> This only limits what the component asks for. The car's screen and the Tesla app can still set more, so it doesn't
> protect your home's wiring.

## Errors

Errors are written to the log, which only shows what happens while you watch it. To see them in Home Assistant with their
history, publish them to a sensor of your own:

```yaml
tesla_ble:
  vin: 5YJ30123456789ABC
  on_error:
    - text_sensor.template.publish:
        id: last_error
        state: !lambda return x.substr(0, 255);  // the longest that Home Assistant accepts

text_sensor:
  - platform: template
    id: last_error
    name: Last error
```

Its history doesn't show when the same error comes twice in a row.

## Several cars

Add each car with its own `id`, and use `device_id` to show the others as their own devices. If more than one car has no
`device_id`, their names start with the `id`, for example "Model 3 Battery level".

```yaml
esphome:
  devices:
    - id: model_y_device
      name: Model Y
      relation: via

tesla_ble:
  - id: model_3
    vin: 5YJ30123456789ABC
  - id: model_y
    vin: 7SAY0123456789ABC
    device_id: model_y_device
```

If you list entities yourself, set `tesla_ble_id` to choose the car. Their names and devices work the same way. One
ESP32 can connect to three Bluetooth devices by default, and each car is one of them.

## Good to know

- While the car sleeps, only its locks, doors and whether someone is inside are checked, which doesn't wake it. The
  other values stay as they were, unless you set `unknown_while_asleep`. If the ESP32 restarts or loses the connection,
  they are unknown until the car wakes up.
- Doors, trunks, the charge port and locks show changes right away, even without streaming. Falling asleep and waking up
  can take until the next check to show.
- While the car is awake, every [group](#polling) that is on is checked. This doesn't stop it from falling asleep: without
  [streaming](#streaming), the car that this was tested with fell asleep 12 to 14 minutes after it was locked.
- Sending a command wakes the car up if needed, which takes about 5 seconds. The door lock works without waking it. A
  command that can't be delivered within 30 seconds is dropped.
- **Passive entry** defaults to off on boot (`restore_mode: ALWAYS_OFF`) and requires a `driver` or `owner` key. While
  it is on, the ESP32 answers the car's Bluetooth proximity requests like a phone key, so pulling a door handle unlocks
  the car and pressing the brake allows driving when the board is close enough. Leaving it on is equivalent to leaving a
  key beside the car, and Bluetooth relay attacks apply — turn it on only when needed (for example from automations).
- When the car is away, values become unknown. Switches, covers and the climate's mode keep their last state, because
  ESPHome can't show them as unknown.

## Troubleshooting

- **Nothing shows a value:** look at the log. If it says that the key has not been paired, follow
  [Pairing with your car](#pairing-with-your-car). If it says nothing, move the ESP32 closer to the car and check the VIN.
- **A command doesn't work:** look at the log, or at your own [error sensor](#errors). The message starts with the name of
  the command.
- **The car keeps disconnecting:** don't set `power_save_mode: none` under `wifi`. Wi-Fi and Bluetooth share one radio, and
  that leaves less time for Bluetooth, above all while the car streams.

## See also

- [TeslaBle2Mqtt](https://github.com/Lenart12/TeslaBle2Mqtt), which does the same over MQTT
- [Tesla's vehicle-command library](https://github.com/teslamotors/vehicle-command), which this component is based on

The component is licensed under GPLv3, and the library in [`lib/vehicle-command`](lib/vehicle-command) under Apache 2.0.
This project is not affiliated with Tesla.
