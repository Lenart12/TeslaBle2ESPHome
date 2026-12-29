# Entities

Everything that the component can create, by platform. [Choosing your own entities](README.md#choosing-your-own-entities)
explains how to list them in your configuration.

The names are for your configuration, and come from Tesla's own library. In Home Assistant the entities have friendlier
names, such as "Battery level" for `usable_battery_level`.

The group is the [polling group](README.md#polling) that an entity belongs to. If it is off, which some are by default,
the entity isn't available. Entities without a group, like the buttons, always are.

Names with a \* never got a value from the car that this was tested with, which only charged with AC. Other cars may
send them.

## Sensor

All values are metric. Home Assistant converts distances, speeds and temperatures if it is set to US units.

| Name | Group | Description |
|---|---|---|
| `usable_battery_level` | `charge` | Battery level in %, without the part that a cold battery can't use right now |
| `battery_level` | `charge` | Total battery level in %, with that part |
| `battery_range` | `charge` | Remaining range in km |
| `charge_energy_added` | `charge` | Energy added in this charging session, in kWh |
| `charge_added_rated` | `charge` | Range added in this charging session, in km |
| `charge_rate` | `charge` | Charging speed, in km of range per hour |
| `charger_power` | `charge` | Charging power in kW |
| `charger_actual_current` | `charge` | Charging current in A |
| `charger_voltage` | `charge` | Charging voltage in V |
| `charger_phases` | `charge` | Number of phases used for charging. A Tesla reports `2` for three phases. |
| `charge_current_request_max` | `charge` | The highest charging current that the car allows right now, in A |
| `charger_pilot_current` | `charge` | The highest charging current that the charger offers, in A |
| `minutes_to_charge_limit` | `charge` | Minutes until the charge limit is reached |
| `inside_temp_celsius`, `outside_temp_celsius` | `climate` | Temperatures in °C |
| `tpms_pressure_fl`, `tpms_pressure_fr`, `tpms_pressure_rl`, `tpms_pressure_rr` | `tire_pressure` | Tire pressures in bar, for the front left, front right, rear left and rear right tire |
| `odometer` | `drive` | Distance driven in km |
| `active_route_minutes_to_arrival`\*, `active_route_miles_to_arrival`\* | `drive` | Minutes and km left on the current route |
| `active_route_traffic_minutes_delay` | `drive` | Delay because of traffic, in minutes |
| `active_route_energy_at_arrival` | `drive` | Expected battery level on arrival, in % |
| `latitude`, `longitude`, `heading` | `location` | Where the car is, and its direction in degrees |
| `now_playing_duration`\* | `media_detail` | The length of what is playing, in seconds |
| `current_limit_mph` | `parental_controls` | The speed limit of the parental controls, in km/h |

The navigation sensors (`active_route_...`, also under [Text sensor](#text-sensor)) depend on what the car sends. On
the car that this was tested with, traffic delay and battery level were for the next stop, and a new route took a few
minutes to appear. Until then, they showed the previous one.

## Binary sensor

| Name | Group | Description |
|---|---|---|
| `front_driver_door`, `front_passenger_door`, `rear_driver_door`, `rear_passenger_door` | `body` | Whether the door is open |
| `window_open_driver_front`, `window_open_passenger_front`, `window_open_driver_rear`, `window_open_passenger_rear` | `closures` | Whether the window is open |
| `user_presence` | `body` | Whether someone is in the car |
| `conn_charge_cable` | `charge` | Whether a charging cable is plugged in |
| `fast_charger_present` | `charge` | Whether a fast charger is connected |
| `battery_heater` | `climate` | Whether the battery is being heated |
| `is_preconditioning` | `climate` | Whether the car is preconditioning |
| `valet_mode` | `closures` | Whether Valet Mode is on |
| `homelink_nearby`\* | `location` | Whether a Homelink device, like a garage door, is near |
| `parental_controls_active` | `parental_controls` | Whether parental controls are on |
| `speed_limit_enabled`, `curfew_enabled` | `parental_controls` | Whether they limit the speed or have a curfew |

## Text sensor

| Name | Group | Description |
|---|---|---|
| `charging_state` | `charge` | For example `Charging`, `Complete` or `Disconnected` |
| `charge_port_latch` | `charge` | Whether the charging cable is locked in place, for example `Engaged` |
| `charge_limit_reason`\* | `charge` | What limits the charging speed: `None`, `Evse` (the charger), `BattTempLow`, `HighSoc` (a nearly full battery) or `Cabin` |
| `fast_charger_type`\* | `charge` | For example `Supercharger` or `Combo` (CCS) |
| `tire_warning` | `tire_pressure` | The tires with a pressure warning, for example `Front left, Rear right (serious)`, or `None` |
| `shift_state` | `drive` | The selected gear, or `Invalid` while the car is off |
| `active_route_destination`\* | `drive` | Where the navigation is going |
| `location_name` | `location` | Roughly where the car is |
| `now_playing_title`, `now_playing_artist` | `media` | What is playing |
| `now_playing_album`, `now_playing_station` | `media_detail` | Its album or radio station |
| `now_playing_source` | `media` | For example `Spotify` or `Bluetooth` |
| `media_playback_status` | `media` | `Stopped`, `Playing` or `Paused` |
| `a2dp_source_name` | `media_detail` | The phone that plays over Bluetooth |
| `charge_schedules` | `charge_schedule` | The charging schedules that are switched on, for example `Home: Mon Tue 23:00-06:00`, or `None`. Home Assistant can't show more than 255 characters. |
| `precondition_schedules` | `preconditioning_schedule` | The same, for preconditioning |

## Button

| Name | Description |
|---|---|
| `flash_lights`, `honk_horn` | Flash the lights or sound the horn |
| `toggle_media_playback` | Play or pause the music. The car refuses this and the next two while nobody is inside. |
| `media_next_track`, `media_previous_track` | Skip to the next or previous track |
| `charge_port_open` | Open the charge port, or unlock the charging cable |
| `remote_drive` | Allow driving without a key |

## Switch

| Name | Group | Description |
|---|---|---|
| `charge_enable_request` | `charge` | Start or stop charging |
| `defrost_mode` | `climate` | Defrost the car |
| `sentry_mode_state` | `closures` | Sentry Mode |
| `steering_wheel_heater` | `climate` | Steering wheel heater |
| `passive_entry` | | Answer the car's passive-entry requests like a phone key (requires `driver` or `owner` role; defaults to off on boot). Leaving it on is like leaving a key beside the car. |

## Number

| Name | Group | Description |
|---|---|---|
| `charge_limit_soc` | `charge` | Charge limit, from 50 to 100 % |
| `charge_current_request` | `charge` | Charging current in A. See [Charging current](README.md#charging-current). |
| `audio_volume` | `media` | Media volume, from 0 to 10. The car refuses changes while nobody is inside. |

## Select

| Name | Group | Description |
|---|---|---|
| `seat_heater_left`, `seat_heater_right` | `climate` | Front seat heaters: `Off`, `Low`, `Med`, `High` or `Auto`. The climate has to be on to change them |
| `seat_heater_rear_left`, `seat_heater_rear_center`, `seat_heater_rear_right` | `climate` | Rear seat heaters: `Off`, `Low`, `Med` or `High` |
| `cabin_overheat_protection` | `climate` | Cabin Overheat Protection: `Off`, `On` or `No A/C`, which only uses the fan |

## Lock, cover and climate

| Name | Type | Group | Description |
|---|---|---|---|
| `vehicle_lock_state` | Lock | `body` | Lock or unlock the car |
| `charge_port` | Cover | `body` | Charge port door |
| `front_trunk` | Cover | `body` | Front trunk. The car can only open it, so closing it does nothing. |
| `rear_trunk` | Cover | `body` | Rear trunk. Only a powered one can be closed. |
| `windows` | Cover | `closures` | Vent or close all windows |
| `climate` | Climate | `climate` | Air conditioning, from 15 to 28 °C on both sides, with presets for Climate Keeper, Dog Mode and Camp Mode |

After the board restarts, covers show open and switches off until the car answers, because ESPHome can't show them as
unknown.

## Diagnostic

Home Assistant shows these separately, under **Diagnostic**.

| Name | Type | Group | Description |
|---|---|---|---|
| `connection_status` | Binary sensor | | Whether the ESP32 is connected to the car |
| `rssi` | Sensor | | Bluetooth signal strength in dBm |
| `local_name`, `mac_address` | Text sensor | | The car's Bluetooth name and address |
| `vehicle_sleep_status` | Text sensor | `body` | `Awake` or `Asleep` |
| `pair` | Button | | Add the ESP32 as a key. See [Pairing with your car](README.md#pairing-with-your-car). |
| `wakeup` | Button | | Wake up the car |
| `charge_state_timestamp` | Text sensor | `charge` | When the car last sent its charging data. Disabled in Home Assistant until you enable it, because it changes all the time. |
| `software_update_status` | Text sensor | `software_update` | The state of a software update, or `No update` |
| `software_update_version` | Text sensor | `software_update` | Its version |
| `software_update_scheduled_time_ms` | Text sensor | `software_update` | When Install was pressed. The installation starts 2 minutes later. |
| `software_update_download_perc`\*, `software_update_install_perc` | Sensor | `software_update` | Progress in %, the installation only while it runs |
| `schedule_software_update` | Button | | Install a waiting software update in 2 minutes. You can't drive until it is done. |
| `cancel_software_update` | Button | | Cancel it within those 2 minutes |
