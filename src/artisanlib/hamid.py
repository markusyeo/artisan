#
# ABOUT
# Hamid H7/H7s (MATCHBOX) roaster BLE support for artisan scope
#
# COPYRIGHT (C) 2010-2026 The artisan team represented by
#   Marko Luther <marko.luther@gmx.net> (maintainer) and all contributors
#
# LICENSE
# This program or module is free software: you can redistribute it and/or modify
# it under the terms of the GNU Affero General Public License as
# published by the Free Software Foundation, either version 3 of the
# License, or (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU Affero General Public License for more details.
#
# You should have received a copy of the GNU Affero General Public License
# along with this program.  If not, see <https://www.gnu.org/licenses/>.

# Hamid H7/H7s BLE driver, built on Artisan's ClientBLE (see ble_port.py).
#
# The roaster offers the Nordic UART service and is discovered by its name prefix.
#
# Telemetry is notified about once per second, always in Celsius, NUL padded:
#   #<ET>,<BT>,<heater>,<fan>;
#
# Commands are newline terminated, one per write:
#   OT1,<n>      heater 0-100
#   IO3,<n>      fan 0-100, with 1-24 raised to 25 by the roaster
#   PID,ON       hand the heater over to the PID of the roaster
#   PID,SV,<t>   PID target in C, ignored while the PID is off
#   PID,OFF      back to manual mode, sets the heater to 0
#
# What the driver takes care of:
#  * The roaster queues commands but may drop one without notice, thus writes are paced, a newer
#    command replaces a waiting one of the same channel, and heater and fan are verified against
#    the telemetry.
#  * In manual mode the roaster cuts the heater if the fan runs below 30. While its PID is on it
#    does not, thus the driver keeps the fan at 30 or above then.
#  * With the PID on, OT1 holds only until the next PID,SV, thus a heater command turns the PID
#    off first.
#  * The heater keeps its last value if the connection drops and there is no over-temperature
#    cut-off, thus turning the heat off is the one command that is kept while disconnected, is
#    repeated until the roaster reports it, and is issued on OFF while recording.

import logging
import threading
import time as libtime
from collections.abc import Callable
from dataclasses import dataclass
from typing import TYPE_CHECKING, Final, override

from artisanlib.ble_port import ClientBLE

if TYPE_CHECKING:
    from bleak.backends.characteristic import BleakGATTCharacteristic # pylint: disable=unused-import

_log: Final[logging.Logger] = logging.getLogger(__name__)


# Hamid H7/H7s BLE name prefix, followed by "_" and 6 hex digits
DEVICE_NAME_HAMID: Final[str] = 'MATCHBOX'

HAMID_SERVICE_UUID: Final[str] = '6e400001-b5a3-f393-e0a9-e50e24dcca9e'
HAMID_WRITE_UUID: Final[str] = '6e400002-b5a3-f393-e0a9-e50e24dcca9e'
HAMID_NOTIFY_UUID: Final[str] = '6e400003-b5a3-f393-e0a9-e50e24dcca9e'

PID_ON: Final[str] = 'PID,ON'
PID_OFF: Final[str] = 'PID,OFF'

MIN_FAN: Final[int] = 25        # lowest fan level above 0 the roaster runs
MIN_PID_FAN: Final[int] = 30    # lowest fan level the driver allows while the roaster PID is on
MAX_SV: Final[float] = 250      # PID targets in C above are refused, most likely they are in Fahrenheit

# readings in C outside of this range are reported by open or shorted probes
MIN_TEMP: Final[float] = -50
MAX_TEMP: Final[float] = 500

HEARTBEAT_INTERVAL: Final[float] = 0.25 # seconds between heartbeat() calls
WRITE_INTERVAL: Final[float] = 1        # minimum seconds between writes
ECHO_TIMEOUT: Final[float] = 3          # seconds to wait for a heater/fan value to show up in the telemetry
MAX_ATTEMPTS: Final[int] = 2            # number of times a heater/fan value is sent if not reported back
TELEMETRY_TIMEOUT: Final[float] = 10    # seconds without telemetry after which the connection is rebuilt
SHUTDOWN_TIMEOUT: Final[float] = 4      # seconds stop_sampling() waits for the heater to be reported off


@dataclass
class Command:
    text: str
    value: int|None = None  # value expected to be reported back, None if there is no feedback
    attempt: int = 1
    before: int = -1        # value reported by the roaster as the command was sent
    sent: float = 0         # time the command was sent


class Hamid_BLE(ClientBLE):

    def __init__(self,
                connected_handler:Callable[[], None]|None = None,
                disconnected_handler:Callable[[], None]|None = None) -> None:
        super().__init__()

        # register Hamid UUIDs
        self.add_device_description(HAMID_SERVICE_UUID, DEVICE_NAME_HAMID)
        self.add_notify(HAMID_NOTIFY_UUID, self.notify_callback)
        self.add_write(HAMID_SERVICE_UUID, HAMID_WRITE_UUID)

        # handlers
        self.connected_handler:Callable[[], None]|None = connected_handler
        self.disconnected_handler:Callable[[], None]|None = disconnected_handler

        # readings (-1 if not available)
        self.TX:float = 0
        self.ET:float = -1
        self.BT:float = -1
        self.heater:int = -1
        self.fan:int = -1

        # send_msg() is called from the GUI thread, heartbeat() from the one of the ClientBLE loop
        # and on_disconnect() from the one of the bleak loop
        self._lock:threading.RLock = threading.RLock()
        self._queue:dict[str, Command] = {}      # commands to be sent by channel, in order
        self._unconfirmed:dict[str, Command] = {} # heater/fan commands sent, but not reported back yet
        self._pid_on:bool|None = None            # state of the roaster PID, None if unknown
        self._heat_left_on:bool = False          # True if the heat was on as the connection got lost
        self._heat_requested:bool = False        # True if the heat was turned on from Artisan
        self._last_write:float = 0
        self._last_telemetry:float = 0

        self.set_heartbeat(HEARTBEAT_INTERVAL)

    def clearData(self) -> None:
        self.ET = -1
        self.BT = -1
        self.heater = -1
        self.fan = -1

    ### ClientBLE interface

    @override
    def on_connect(self) -> None:
        self._last_telemetry = libtime.monotonic()
        if self.connected_handler is not None:
            self.connected_handler()

    @override
    def on_disconnect(self) -> None:
        with self._lock:
            self._heat_left_on = self.heater > 0 or self._pid_on is True
            # a heater or fan value must not be applied at some later time on reconnect,
            # but turning the heat off has to get through
            heat_off = any(c.get('heater') is not None and c['heater'].value == 0
                            for c in (self._queue, self._unconfirmed))
            self._queue = {}
            self._unconfirmed = {}
            if self._pid_on is False:
                self._pid_on = None # someone else might turn it on
            if heat_off:
                self._heat_off()
            self.clearData()
        if self.disconnected_handler is not None:
            self.disconnected_handler()

    # NOTE: all writes are issued from here. An exception would end the ClientBLE connect loop
    @override
    def heartbeat(self) -> None:
        if self.connected()[0] is None:
            return
        now = libtime.monotonic()
        if now - self._last_telemetry > TELEMETRY_TIMEOUT:
            _log.info('no telemetry received, reconnecting')
            self._last_telemetry = now
            self.clearData()
            self._disconnect()
            return
        with self._lock:
            self._check_unconfirmed(now)
            if self._pid_on and -1 < self.fan < MIN_PID_FAN and 'fan' not in self._queue and 'fan' not in self._unconfirmed:
                self._set_fan(MIN_PID_FAN)
            if not self._queue or now - self._last_write < WRITE_INTERVAL:
                return
            channel = next(iter(self._queue))
            command = self._queue.pop(channel)
            command.before = (self.heater if channel == 'heater' else self.fan)
            command.sent = now
            self._last_write = now
            if command.value is not None:
                self._unconfirmed[channel] = command
            if channel == 'pid':
                self._pid_on = None # until the write succeeded
        self._write(channel, command)

    def _write(self, channel:str, command:Command) -> None:
        if self._logging:
            _log.info('send: %s', command.text)
        success:bool = False
        try:
            success = self.send(f'{command.text}\n'.encode('ascii'), response=True)
        except Exception as e: # pylint: disable=broad-except
            _log.error('failed to send %s: %s', command.text, e)
        with self._lock:
            if success:
                if channel == 'pid':
                    self._pid_on = command.text == PID_ON
            elif self.connected()[0] is not None and channel not in self._queue:
                # retry if there is no newer one, first as PID,OFF has to stay before a heater command
                self._unconfirmed.pop(channel, None)
                self._queue = {channel: command, **self._queue}

    # sends those heater/fan values again that did not show up in the telemetry
    def _check_unconfirmed(self, now:float) -> None:
        for channel, command in list(self._unconfirmed.items()):
            reported = (self.heater if channel == 'heater' else self.fan)
            if reported == command.value:
                del self._unconfirmed[channel]
            elif now - command.sent > ECHO_TIMEOUT:
                del self._unconfirmed[channel]
                heat_off = channel == 'heater' and command.value == 0
                # a value that changed to another one was adjusted at the roaster and is left alone
                if heat_off or (reported == command.before and command.attempt < MAX_ATTEMPTS):
                    command.attempt += 1
                    self._queue.setdefault(channel, command)
                else:
                    _log.info('%s not applied, roaster reports %s', command.text, reported)

#-----

    def notify_callback(self, _characteristic:'BleakGATTCharacteristic', data:bytearray) -> None:
        if self._logging:
            _log.info('received: %s', data)
        try:
            msg = bytes(data).decode('ascii').strip('\x00\r\n ')
            if not (msg.startswith('#') and msg.endswith(';')):
                # the end is missing if the message does not fit the MTU, which could cut off digits
                raise ValueError('incomplete message')
            et, bt, heater, fan = msg[1:-1].split(',')
            ET, BT = float(et), float(bt)
            self.heater, self.fan = int(heater), int(fan)
            self.ET = (ET if MIN_TEMP < ET < MAX_TEMP else -1)
            self.BT = (BT if MIN_TEMP < BT < MAX_TEMP else -1)
            self._last_telemetry = libtime.monotonic()
        except ValueError as e:
            _log.debug('telemetry %s ignored: %s', data, e)

#----- control

    # the command interface addressed by the hamid(<target>[,<value>]) Artisan IO Command
    #   heater,<0-100>  set the heater        fan,<0-100>  set the fan
    #   pidon / pidoff  turn the PID of the roaster on/off; off sets the heater to 0
    #   pid,<t>         target temperature in C of the PID of the roaster
    def send_msg(self, target:str, value:float = 0) -> None:
        with self._lock:
            if target == 'pidoff' or (target == 'heater' and round(value) <= 0):
                self._heat_off()
            elif self.connected()[0] is None:
                _log.info('not connected, command %s,%s dropped', target, value)
            elif target == 'heater':
                self._heat_requested = True
                self._set_heater(min(100, round(value)))
            elif target == 'fan':
                self._set_fan(max(0, min(100, round(value))))
            elif target == 'pidon':
                self._heat_requested = True
                self._start_pid()
            elif target == 'pid':
                if value > MAX_SV:
                    _log.error('PID target %s refused', value)
                elif value > 0 and self._pid_active():
                    self._enqueue('sv', Command(f'PID,SV,{value:.1f}'))
            else:
                _log.info('Hamid command <%s> not recognized', target)

    # True if the PID of the roaster is on or about to be turned on
    def _pid_active(self) -> bool:
        pid = self._queue.get('pid')
        return self._pid_on is True if pid is None else pid.text == PID_ON

    # a newer command replaces one of the same channel, but is moved to the end to keep the order
    def _enqueue(self, channel:str, command:Command) -> None:
        self._queue.pop(channel, None)
        self._unconfirmed.pop(channel, None)
        self._queue[channel] = command

    def _heat_off(self) -> None:
        fan = self._queue.get('fan')
        self._queue = {}
        self._enqueue('heater', Command('OT1,0', 0))
        if self._pid_on is not False:
            self._enqueue('pid', Command(PID_OFF))
        if fan is not None:
            self._queue['fan'] = fan

    def _set_heater(self, value:int) -> None:
        self._queue.pop('sv', None)
        if self._pid_active() or (self._pid_on is None and 'pid' not in self._queue):
            self._enqueue('pid', Command(PID_OFF))
        self._enqueue('heater', Command(f'OT1,{value}', value))

    def _set_fan(self, value:int) -> None:
        if self._pid_active():
            value = max(MIN_PID_FAN, value)
        elif 0 < value < MIN_FAN:
            value = MIN_FAN
        self._enqueue('fan', Command(f'IO3,{value}', value))

    def _start_pid(self) -> None:
        self._queue.pop('heater', None)
        self._unconfirmed.pop('heater', None)
        fan = self._queue.get('fan')
        if (self.fan if fan is None or fan.value is None else fan.value) < MIN_PID_FAN:
            self._enqueue('fan', Command(f'IO3,{MIN_PID_FAN}', MIN_PID_FAN))
        self._enqueue('pid', Command(PID_ON))

#-----

    def start_sampling(self) -> None:
        self.clearData()
        # start the BLE loop
        self.start()

    # turns the heat off if stopped while recording or if it was turned on from Artisan (eg. to preheat),
    # as otherwise the heater would keep running unsupervised
    # returns False if the heat might still be on
    # NOTE: not named disconnect() as that would shadow QObject.disconnect()
    def stop_sampling(self, recording:bool) -> bool:
        res:bool = True
        try:
            if recording or self._heat_requested:
                res = self._shutdown_heat()
        except Exception as e: # pylint: disable=broad-except
            _log.exception(e)
            res = False
        self.stop()
        return res

    def _heat_is_off(self) -> bool:
        with self._lock:
            return self.heater == 0 and not self._pid_active() and not {'heater', 'pid'} & self._queue.keys()

    def _shutdown_heat(self) -> bool:
        if self.connected()[0] is None:
            return not self._heat_left_on
        if self._heat_is_off():
            return True
        self.send_msg('heater', 0)
        deadline = libtime.monotonic() + SHUTDOWN_TIMEOUT
        while libtime.monotonic() < deadline:
            if self._heat_is_off():
                return True
            libtime.sleep(0.05)
        return self.heater == 0
