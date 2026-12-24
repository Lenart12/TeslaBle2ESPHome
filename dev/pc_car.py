#!/usr/bin/python3
"""Poses as a Tesla with this PC's Bluetooth (BlueZ), using the simulated car from car/build.sh.

Commands on stdin:
  drop           lose the link once; the car keeps advertising
  away | back    drive out of range and return
  deaf | hear    accept writes but don't answer, like at the edge of range
  sleep | wake   and any JSON, see car/main.go
"""

import hashlib
import os
import struct
import subprocess
import sys
import time
from pathlib import Path

import dbus
import dbus.mainloop.glib
import dbus.service
from gi.repository import GLib, GLibUnix

DATA = Path(__file__).parent / "data"
VIN = os.environ.get("VIN", "5YJ30123456789ABC")
NAME = f"S{hashlib.sha1(VIN.encode()).hexdigest()[:16]}C"
ADAPTER = "/org/bluez/hci0"
UUID = "0000021{}-b2d1-43f0-9b88-960cebf8b91e"
PROPERTIES = "org.freedesktop.DBus.Properties"
SERVICE = "org.bluez.GattService1"
CHARACTERISTIC = "org.bluez.GattCharacteristic1"
ADVERTISEMENT = "org.bluez.LEAdvertisement1"


def log(text):
    print(time.strftime("%H:%M:%S"), text, flush=True)


class Object(dbus.service.Object):
    def __init__(self, bus, path, interface, properties):
        super().__init__(bus, path)
        self.path, self.interface, self.properties = dbus.ObjectPath(path), interface, properties

    @dbus.service.method(PROPERTIES, in_signature="s", out_signature="a{sv}")
    def GetAll(self, interface):
        return self.properties

    @dbus.service.signal(PROPERTIES, signature="sa{sv}as")
    def PropertiesChanged(self, interface, changed, invalidated):
        pass

    @dbus.service.method(ADVERTISEMENT)
    def Release(self):
        log("BlueZ stopped advertising")


class ToVehicle(Object):
    @dbus.service.method(CHARACTERISTIC, in_signature="aya{sv}")
    def WriteValue(self, value, options):
        car.received(bytes(value), options)


class FromVehicle(Object):
    @dbus.service.method(CHARACTERISTIC)
    def StartNotify(self):
        log("the client subscribed")

    @dbus.service.method(CHARACTERISTIC)
    def StopNotify(self):
        log("the client unsubscribed")


class Application(dbus.service.Object):
    def __init__(self, bus, objects):
        super().__init__(bus, "/car")
        self.objects = objects

    @dbus.service.method("org.freedesktop.DBus.ObjectManager", out_signature="a{oa{sa{sv}}}")
    def GetManagedObjects(self):
        return {o.path: {o.interface: o.properties} for o in self.objects}


class Car:
    def __init__(self, bus):
        self.bus = bus
        self.incoming, self.last, self.mtu = b"", 0.0, 23
        self.deaf = self.advertising = False
        service = Object(bus, "/car/service", SERVICE, {"UUID": UUID.format(1), "Primary": True})
        to = ToVehicle(bus, "/car/service/to", CHARACTERISTIC, {
            "UUID": UUID.format(2), "Service": service.path, "Flags": dbus.Array(["write", "write-without-response"], "s")})
        self.out = FromVehicle(bus, "/car/service/from", CHARACTERISTIC, {
            "UUID": UUID.format(3), "Service": service.path, "Flags": dbus.Array(["indicate"], "s")})
        self.app = Application(bus, [service, to, self.out])
        often = dbus.UInt32(100)  # ms. A Tesla sends beacons all the time, but the default is more than a second.
        self.advertisement = Object(
            bus,
            "/car/advertisement",
            ADVERTISEMENT,
            {"Type": "peripheral", "LocalName": NAME, "MinInterval": often, "MaxInterval": often},
        )

        control, self.control = os.pipe()
        self.process = subprocess.Popen(
            ["sh", "-c", f'exec "$0" 3<&{control}', str(DATA / "car")], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            bufsize=0, pass_fds=[control], env=os.environ | {"VIN": VIN, "CAR_DIR": str(DATA)})
        os.close(control)
        GLibUnix.fd_add_full(GLib.PRIORITY_DEFAULT, self.process.stdout.fileno(), GLib.IOCondition.IN | GLib.IOCondition.HUP, self.answered)
        GLibUnix.fd_add_full(GLib.PRIORITY_DEFAULT, sys.stdin.fileno(), GLib.IOCondition.IN | GLib.IOCondition.HUP, self.command)
        bus.add_signal_receiver(self.changed, "PropertiesChanged", PROPERTIES, "org.bluez", path_keyword="path")
        bus.watch_name_owner("org.bluez", self.bluez)

    def manager(self, name):
        return dbus.Interface(self.bus.get_object("org.bluez", ADAPTER), f"org.bluez.{name}Manager1")

    def bluez(self, owner):  # also after bluetoothd crashed and came back
        self.advertising = False
        if owner:
            GLib.timeout_add(500, self.register)
        else:
            log("bluetoothd is gone")

    def register(self):
        self.manager("Gatt").RegisterApplication("/car", {}, reply_handler=lambda: self.advertise(True), error_handler=log)

    def advertise(self, on):
        if on == self.advertising:
            return
        self.advertising = on
        if on:
            self.manager("LEAdvertising").RegisterAdvertisement(
                self.advertisement.path, {}, reply_handler=lambda: log(f"advertising as {NAME}"), error_handler=log)
        else:
            self.manager("LEAdvertising").UnregisterAdvertisement(self.advertisement.path)
            log("stopped advertising")

    def changed(self, interface, values, _, path):
        if interface == "org.bluez.Device1" and "Connected" in values:
            log(f"{path[-17:]} {'connected' if values['Connected'] else 'disconnected'}")
            self.incoming = b""

    def disconnect(self):
        objects = dbus.Interface(self.bus.get_object("org.bluez", "/"), "org.freedesktop.DBus.ObjectManager")
        for path, interfaces in objects.GetManagedObjects().items():
            device = interfaces.get("org.bluez.Device1", {})
            if device.get("Connected") and path == getattr(self, "client", None):
                dbus.Interface(self.bus.get_object("org.bluez", path), "org.bluez.Device1").Disconnect(
                    reply_handler=lambda: None, error_handler=log)

    def received(self, value, options):
        self.client, self.mtu = options.get("device"), int(options.get("mtu", 23))
        if self.deaf:
            return
        if time.monotonic() - self.last > 1:  # like the real car
            self.incoming = b""
        self.last = time.monotonic()
        self.incoming += value
        while len(self.incoming) >= 2 and len(self.incoming) >= (end := 2 + struct.unpack(">H", self.incoming[:2])[0]):
            self.process.stdin.write(self.incoming[:end])
            self.incoming = self.incoming[end:]

    def answered(self, *_):
        data = self.read(2)
        data += self.read(struct.unpack(">H", data)[0])
        for i in range(0, len(data), self.mtu - 3):
            value = dbus.Array(data[i : i + self.mtu - 3], "y")
            self.out.PropertiesChanged(CHARACTERISTIC, {"Value": value}, [])
        return True

    def read(self, size):  # unbuffered, because GLib only sees what is still in the pipe
        data = b""
        while len(data) < size:
            if not (part := self.process.stdout.read(size - len(data))):
                sys.exit("the simulated car stopped")
            data += part
        return data

    def command(self, *_):
        lines = os.read(sys.stdin.fileno(), 65536).decode()
        for line in lines.splitlines():
            self.run(line.strip())
        return bool(lines)

    def run(self, line):
        log(f"> {line}")
        if line == "drop":
            self.disconnect()
        elif line == "away":
            self.advertise(False)
            self.disconnect()
        elif line == "back":
            self.advertise(True)
        elif line in ("deaf", "hear"):
            self.deaf = line == "deaf"
        elif line:
            os.write(self.control, f"{line}\n".encode())


dbus.mainloop.glib.DBusGMainLoop(set_as_default=True)
car = Car(dbus.SystemBus())
try:
    GLib.MainLoop().run()
except KeyboardInterrupt:
    pass
