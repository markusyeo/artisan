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
#  * Other devices offer the same service, and one without a name gets connected too, thus nothing
#    is sent to those before valid telemetry was received.
#  * The roaster queues commands but may drop one without notice, thus writes are paced, a newer
#    command replaces a waiting one of the same channel, and heater and fan are verified against
#    the telemetry. A reading counts only if it was received after the write.
#  * The state of the roaster PID is not reported, thus the heater is turned off before PID,ON. If
#    that gets lost the heater stays off, instead of at its last manual value.
#  * The roaster PID computes the heater only as it receives a target, thus the last target is
#    repeated. Without the heater would stay at its last value whatever the temperature.
#  * With the PID on, OT1 holds only until the next PID,SV, thus a heater command turns the PID
#    off first.
#  * In manual mode the roaster cuts the heater if the fan runs below 30. While its PID is on it
#    does not, thus the driver raises the fan if a running heater is reported together with a low fan.
#  * There is no over-temperature cut-off, thus the driver turns the heater off on high BT.
#  * The heater keeps its last value if the connection drops, thus commands which reduce the heat
#    are kept while disconnected, turning the heater off is repeated until the roaster reports it,
#    and it is issued on OFF while recording or if the heat was turned on from Artisan.

import logging
import threading
import time as libtime
from collections.abc import Callable
from dataclasses import dataclass
from typing import TYPE_CHECKING, Final, override

from PyQt6.QtWidgets import QApplication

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
MIN_HEAT_FAN: Final[int] = 30   # lowest fan level the heater is allowed to run with
MAX_SV: Final[float] = 250      # PID targets in C above are refused, most likely they are in Fahrenheit
BT_CUTOFF_TEMP: Final[float] = 250 # on BT readings in C above the heater is turned off

# readings in C outside of this range are reported by open or shorted probes
MIN_TEMP: Final[float] = -50
MAX_TEMP: Final[float] = 500

HEARTBEAT_INTERVAL: Final[float] = 0.25 # seconds between heartbeat() calls
WRITE_INTERVAL: Final[float] = 1        # minimum seconds between writes
TARGET_INTERVAL: Final[float] = 2       # seconds between PID targets, the roaster PID computes at most every 1.5s
ECHO_DELAY: Final[float] = 0.5          # telemetry received sooner after a write might still report the previous state
ECHO_TIMEOUT: Final[float] = 3          # seconds to wait for a heater/fan value to show up in the telemetry
MAX_ATTEMPTS: Final[int] = 2            # number of times a command is sent if it has no effect
CONFIRMATIONS: Final[int] = 2           # number of successive readings that trigger the fan minimum and the BT cut-off
STALE_TIMEOUT: Final[float] = 3         # seconds without telemetry after which the readings are dropped
TELEMETRY_TIMEOUT: Final[float] = 10    # seconds without telemetry after which the connection is rebuilt
SHUTDOWN_TIMEOUT: Final[float] = 6      # seconds stop_sampling() waits for the heater to be reported off
MESSAGE_INTERVAL: Final[float] = 10     # seconds before the same message is shown again


@dataclass
class Command:
    text: str
    value: int|None = None  # value expected to be reported back, None if there is no feedback
    attempt: int = 1
    before: int = -1        # value reported by the roaster as the command was sent
    sent: float = 0         # time the write of the command completed


class Hamid_BLE(ClientBLE):

    def __init__(self,
                connected_handler:Callable[[], None]|None = None,
                disconnected_handler:Callable[[], None]|None = None,
                message_handler:Callable[[str], None]|None = None) -> None:
        super().__init__()

        # register Hamid UUIDs
        self.add_device_description(HAMID_SERVICE_UUID, DEVICE_NAME_HAMID)
        self.add_notify(HAMID_NOTIFY_UUID, self.notify_callback)
        self.add_write(HAMID_SERVICE_UUID, HAMID_WRITE_UUID)

        # handlers
        self.connected_handler:Callable[[], None]|None = connected_handler
        self.disconnected_handler:Callable[[], None]|None = disconnected_handler
        self.message_handler:Callable[[str], None]|None = message_handler # to inform the user

        # readings (-1 if not available)
        self.TX:float = 0
        self.ET:float = -1
        self.BT:float = -1
        self.heater:int = -1
        self.fan:int = -1

        # send_msg() is called from the GUI thread, heartbeat() from the one of the ClientBLE loop
        # and notify_callback() and on_disconnect() from the one of the bleak loop
        self._lock:threading.RLock = threading.RLock()
        self._queue:dict[str, Command] = {}       # commands to be sent by channel (heater, fan, pid), in order
        self._unconfirmed:dict[str, Command] = {} # heater/fan commands sent, but not reported back yet
        self._identified:bool = False             # True if the connected device is known to be a Hamid roaster
        self._offline_heater:int|None = None      # heater value requested while disconnected

        self._pid_on:bool|None = None             # state of the roaster PID, None if unknown
        self._pid_start:Command|None = None       # the PID,ON command sent, until the PID turned the heater on
        self._target:float|None = None            # target of the roaster PID
        self._targets_sent:int = 0                # number of targets sent since PID,ON
        self._last_target:float = 0

        self._heat_requested:bool = False         # True if the heat was turned on from Artisan
        self._heat_on:bool = False                # True if heat was sent or reported, until it is reported off
        self._low_fan:int = 0                     # number of successive readings with the heater on and a low fan
        self._over_temp:int = 0                   # number of successive readings with a too high BT

        self._last_write:float = 0
        self._last_heat_write:float = 0           # time of the last write that affects the heater, inf while it is written
        self._last_telemetry:float = 0
        self._last_message:tuple[str, float] = ('', 0)

        self.set_heartbeat(HEARTBEAT_INTERVAL)

    def clearData(self) -> None:
        self.ET = -1
        self.BT = -1
        self.heater = -1
        self.fan = -1

    # shows the text to the user, but the same one not on every sampling
    def _message(self, text:str) -> None:
        _log.info(text)
        now = libtime.monotonic()
        if self.message_handler is not None and (text != self._last_message[0] or now - self._last_message[1] > MESSAGE_INTERVAL):
            self._last_message = (text, now)
            self.message_handler(text)

    ### ClientBLE interface

    @override
    def on_connect(self) -> None:
        self._last_telemetry = libtime.monotonic()
        if self.connected_handler is not None:
            self.connected_handler()

    @override
    def on_disconnect(self) -> None:
        self._connection_lost()
        if self.disconnected_handler is not None:
            self.disconnected_handler()

    def _connection_lost(self) -> None:
        with self._lock:
            # a pending heater value is applied on reconnect if it reduces the heat, anything else is dropped
            pending = self._queue.get('heater') or self._unconfirmed.get('heater')
            if pending is not None:
                self._offline_heater = pending.value
            elif 'pid' in self._queue and self._queue['pid'].text == PID_OFF:
                # the heater was turned off, but the PID is still on and would turn it on again with the next target
                self._offline_heater = 0
            self._queue = {}
            self._unconfirmed = {}
            self._pid_start = None
            if self._pid_on is False:
                self._pid_on = None # someone else might turn it on
            self._identified = False
            self._low_fan = 0
            self._over_temp = 0
            self.clearData()

    # True if the last telemetry is recent enough to report the effect of a write completed at the given time
    def _telemetry_covers(self, write_time:float) -> bool:
        return write_time == 0 or self._last_telemetry > write_time + ECHO_DELAY

    # NOTE: all writes are issued from here. An exception would end the ClientBLE connect loop
    @override
    def heartbeat(self) -> None:
        service_uuid, device_name = self.connected()
        if service_uuid is None:
            return
        now = libtime.monotonic()
        silence = now - self._last_telemetry
        if silence > TELEMETRY_TIMEOUT:
            _log.info('no telemetry received, reconnecting')
            self._last_telemetry = now
            self._connection_lost()
            self._disconnect()
            return
        with self._lock:
            if silence > STALE_TIMEOUT:
                self.clearData()
            if device_name is not None and device_name.startswith(DEVICE_NAME_HAMID):
                self._identified = True
            if not self._identified:
                return
            self._check_readings()
            self._check_unconfirmed(now)
            self._check_pid_start()
            channel, command = self._next_command(now)
        if command is not None:
            self._write(channel, command)

    # returns the next command to be sent, if any, and its channel
    def _next_command(self, now:float) -> tuple[str, Command|None]:
        if now - self._last_write < WRITE_INTERVAL:
            return '', None
        # PID,ON goes last and has to wait until the heater is reported off and the fan as running
        starting = 'pid' in self._queue and self._queue['pid'].text == PID_ON
        channel = next((c for c in self._queue if c != 'pid' or not starting), 'pid' if starting and not self._unconfirmed else '')
        command:Command|None = None
        if self._pid_on is True and not starting and self._target is not None and now - self._last_target >= TARGET_INTERVAL:
            channel, command = 'target', Command(f'PID,SV,{self._target:.1f}')
            self._last_target = now
        elif channel == 'pid' and starting and self.fan < MIN_HEAT_FAN:
            del self._queue['pid']
            self._target = None
            self._message(QApplication.translate('Message', 'Hamid PID not started'))
        elif channel != '':
            command = self._queue.pop(channel)
        if command is not None:
            self._last_write = now
            if channel in {'heater', 'fan'}:
                command.before = (self.heater if channel == 'heater' else self.fan)
                self._unconfirmed[channel] = command
            elif channel == 'pid':
                self._pid_on = None # until the write succeeded
            if channel != 'fan':
                self._last_heat_write = float('inf')
                if command.value != 0 and command.text != PID_OFF:
                    self._heat_on = True
        return channel, command

    def _write(self, channel:str, command:Command) -> None:
        if self._logging:
            _log.info('send: %s', command.text)
        success:bool = False
        try:
            success = self.send(f'{command.text}\n'.encode('ascii'), response=True)
        except Exception as e: # pylint: disable=broad-except
            _log.error('failed to send %s: %s', command.text, e)
        with self._lock:
            command.sent = libtime.monotonic()
            if channel != 'fan':
                self._last_heat_write = command.sent
            if success:
                if channel == 'pid':
                    self._pid_on = command.text == PID_ON
                    self._pid_start = (command if self._pid_on else None)
                    self._targets_sent = 0
                elif channel == 'target':
                    self._targets_sent += 1
            elif self.connected()[0] is not None and channel != 'target': # targets are repeated anyhow
                self._unconfirmed.pop(channel, None)
                self._requeue(channel, command)

    # puts a command to be sent again first as PID,OFF has to stay before a heater command, but not
    # ahead of those which turn the heater off, and drops it if there is a newer one
    def _requeue(self, channel:str, command:Command) -> None:
        if channel not in self._queue:
            if ('heater' in self._queue and self._queue['heater'].value == 0) or (channel == 'heater' and 'pid' in self._queue):
                self._queue[channel] = command
            else:
                self._queue = {channel: command, **self._queue}

    # sends those heater/fan values again that did not show up in the telemetry
    def _check_unconfirmed(self, now:float) -> None:
        for channel, command in list(self._unconfirmed.items()):
            reported = (self.heater if channel == 'heater' else self.fan)
            heat_off = channel == 'heater' and command.value == 0
            covered = self._telemetry_covers(command.sent)
            timeout = now - command.sent > ECHO_TIMEOUT
            if covered and reported == command.value:
                del self._unconfirmed[channel]
            elif (covered and timeout) or (heat_off and (covered or timeout)):
                del self._unconfirmed[channel]
                # a value that changed to another one was adjusted at the roaster and is left alone
                adjusted = command.before not in {-1, reported}
                refused = channel == 'heater' and not heat_off and reported == 0 and self.fan < MIN_HEAT_FAN
                if refused:
                    self._message(QApplication.translate('Message', 'Hamid heater needs the fan at {}% or above').format(MIN_HEAT_FAN))
                if heat_off or (not adjusted and command.attempt < MAX_ATTEMPTS):
                    command.attempt += 1
                    self._requeue(channel, command)
                elif not adjusted and not refused:
                    self._message(QApplication.translate('Message', '{} not applied').format(f'Hamid {channel} {command.value}%'))

    # the PID never sets the heater to 0, thus a heater that stays off reveals a lost PID,ON
    def _check_pid_start(self) -> None:
        if self._pid_start is not None:
            if self.heater > 0:
                self._pid_start = None
            elif self.heater == 0 and self._targets_sent > 1 and self._telemetry_covers(self._last_heat_write):
                command = self._pid_start
                self._pid_start = None
                if command.attempt < MAX_ATTEMPTS:
                    command.attempt += 1
                    self._requeue('pid', command)
                else:
                    self._message(QApplication.translate('Message', 'Hamid PID not started'))

    # applies the rules the roaster does not take care of itself
    def _check_readings(self) -> None:
        if self._offline_heater == 0 or (self._offline_heater is not None and self.heater != -1):
            value = self._offline_heater
            self._offline_heater = None
            if value == 0:
                self._heat_off()
            elif value < self.heater or self._pid_on is True:
                self._set_heater(min(value, self.heater))
        if self._over_temp >= CONFIRMATIONS and (self._pid_active() or
                (self.heater > 0 and not any(c['heater'].value == 0 for c in (self._queue, self._unconfirmed) if 'heater' in c))):
            self._message(QApplication.translate('Message', 'Hamid BT too high, heater turned off'))
            self._heat_off()
        elif self._low_fan >= CONFIRMATIONS and 'fan' not in self._queue and 'fan' not in self._unconfirmed:
            self._enqueue('fan', Command(f'IO3,{MIN_HEAT_FAN}', MIN_HEAT_FAN))

#-----

    def notify_callback(self, _characteristic:'BleakGATTCharacteristic', data:bytearray) -> None:
        if self._logging:
            _log.info('received: %s', data)
        try:
            msg = bytes(data).decode('ascii').strip('\x00\r\n ')
            if not (msg.startswith('#') and msg.endswith(';')):
                # the end is missing if the message does not fit the MTU, which could cut off digits
                raise ValueError('incomplete message')
            et, bt, heater_str, fan_str = msg[1:-1].split(',')
            ET, BT, heater, fan = float(et), float(bt), int(heater_str), int(fan_str)
        except ValueError as e:
            _log.debug('telemetry %s ignored: %s', data, e)
            return
        with self._lock:
            self.ET = (ET if MIN_TEMP < ET < MAX_TEMP else -1)
            self.BT = (BT if MIN_TEMP < BT < MAX_TEMP else -1)
            self.heater, self.fan = heater, fan
            self._last_telemetry = libtime.monotonic()
            self._identified = True
            self._low_fan = (self._low_fan + 1 if heater > 0 and fan < MIN_HEAT_FAN else 0)
            self._over_temp = (self._over_temp + 1 if self.BT > BT_CUTOFF_TEMP else 0)
            if heater > 0:
                self._heat_on = True
            elif self._pid_on is not True and self._telemetry_covers(self._last_heat_write):
                self._heat_on = False

#----- control

    # the command interface addressed by the hamid(<target>[,<value>]) Artisan IO Command
    #   heater,<0-100>  set the heater        fan,<0-100>  set the fan
    #   pidon / pidoff  turn the PID of the roaster on/off; off sets the heater to 0
    #   pid,<t>         target temperature in C of the PID of the roaster
    def send_msg(self, target:str, value:float = 0) -> None:
        with self._lock:
            heater = (max(0, min(100, round(value))) if target == 'heater' else 0)
            if target not in {'heater', 'fan', 'pidon', 'pidoff', 'pid'}:
                _log.info('Hamid command <%s> not recognized', target)
            elif target == 'pid':
                if value > MAX_SV:
                    _log.error('PID target %s refused', value)
                elif value > 0 and self._pid_active():
                    self._target = value
            elif self.connected()[0] is None:
                self._message(QApplication.translate('Message', '{} not connected').format('Hamid'))
                if target in {'heater', 'pidoff'}:
                    self._offline_heater = heater
            elif target == 'fan':
                self._set_fan(max(0, min(100, round(value))))
            elif target == 'pidoff' or (target == 'heater' and heater == 0):
                self._heat_off()
            elif self._over_temp >= CONFIRMATIONS:
                self._message(QApplication.translate('Message', 'Hamid BT too high, heater turned off'))
            elif target == 'heater':
                self._set_heater(heater)
            else:
                self._start_pid()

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
        self._target = None
        self._offline_heater = None
        self._enqueue('heater', Command('OT1,0', 0))
        if self._pid_on is not False:
            self._enqueue('pid', Command(PID_OFF))
        if fan is not None:
            self._queue['fan'] = fan

    def _set_heater(self, value:int) -> None:
        self._heat_requested = self._heat_requested or value > 0
        self._target = None
        self._offline_heater = None
        if self._pid_active() or (self._pid_on is None and 'pid' not in self._queue):
            self._enqueue('pid', Command(PID_OFF))
        self._enqueue('heater', Command(f'OT1,{value}', value))

    def _set_fan(self, value:int) -> None:
        # once started, a heater that is off reveals that the PID ended by itself
        if self._pid_active() and ('pid' in self._queue or self._pid_start is not None or self.heater != 0):
            value = max(MIN_HEAT_FAN, value)
        elif 0 < value < MIN_FAN:
            value = MIN_FAN
        self._enqueue('fan', Command(f'IO3,{value}', value))

    def _start_pid(self) -> None:
        if self._pid_active() and ('pid' in self._queue or self.heater != 0):
            return # about to be started or running already
        self._heat_requested = True
        fan = self._queue.get('fan') or self._unconfirmed.get('fan')
        self._target = None
        self._offline_heater = None
        self._enqueue('heater', Command('OT1,0', 0))
        if (self.fan if fan is None or fan.value is None else fan.value) < MIN_HEAT_FAN:
            self._enqueue('fan', Command(f'IO3,{MIN_HEAT_FAN}', MIN_HEAT_FAN))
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

    # NOTE: a reading of 0 counts only if it was received after the last command that affects the heater
    def _heat_is_off(self) -> bool:
        with self._lock:
            return (self.heater == 0 and not self._heat_on and not {'heater', 'pid'} & self._queue.keys() and
                self._telemetry_covers(self._last_heat_write))

    def _shutdown_heat(self) -> bool:
        if self.connected()[0] is not None:
            self.send_msg('heater', 0) # always sent, as the last reading might be outdated
            deadline = libtime.monotonic() + SHUTDOWN_TIMEOUT
            while libtime.monotonic() < deadline and not self._heat_is_off():
                libtime.sleep(0.05)
            if self._identified:
                return self._heat_is_off()
        return not self._heat_on
