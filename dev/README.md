# Development setup

Home Assistant in Docker, an ESP32-C3 on USB, and this PC's Bluetooth posing as the car.

1. Put your 2.4 GHz Wi-Fi in `secrets.yaml`. It is ignored by git.
2. Build the car once with `car/build.sh`, which needs Go.
3. Start everything:

   ```bash
   docker compose up -d                                 # http://localhost:8123
   esphome run tesla.yaml --device /dev/ttyACM0         # or everything.yaml, with all polling groups
   mkfifo data/control                                  # once
   python3 pc_car.py <> data/control                    # needs dbus-python and PyGObject
   ```

4. In Home Assistant, add the discovered device with the `api_key` from `secrets.yaml`. Then press **Pair**, which the
   car accepts without a key card.

Control the car with, for example, `echo away > data/control`:

| Command | Effect |
|---|---|
| `drop` | Loses the link once |
| `away`, `back` | Drives out of range and returns |
| `deaf`, `hear` | Accepts messages without answering, and answers again |
| `sleep`, `wake` | Falls asleep and wakes up |
| `{"charge_state": {"battery_level": 20}}` | Changes any value, with the names from `vehicle.proto` |
| `body {"userPresence": "VEHICLE_USER_PRESENCE_PRESENT"}` | The same for the body, with the names from `vcsec.proto` |

The car's keys and pairings are in `data/`. Delete `paired.txt` there and restart the car to unpair the board.

## A real car

`car.yaml` is for the car whose VIN is in `real_vin` in `secrets.yaml`. `capture.py` records a session to `data/sessions`,
including every reply of the car. With `/dev/ttyACM0` as its argument, it works without Wi-Fi. The recordings contain
its position, so don't share them. To see how the car sleeps, use `sleep.yaml`, which polls like a new user's board.
