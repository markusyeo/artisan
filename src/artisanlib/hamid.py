#
# ABOUT
# Hamid H7/H7s BLE support for artisan scope
#
# The Hamid H7/H7s (BLE name prefix MATCHBOX) exposes a BLE serial link that
# accepts TC4/aArtisan-style text commands terminated by a newline:
#   IO3,<n>  IO3,up  IO3,down     -- fan (0-100, device-sized up/down steps)
#   OT1,<n>  OT1,up  OT1,down     -- heater (0-100)
#   PID,on   PID,off  PID,SV,<n>  -- PID mode and target
# and notifies telemetry about once per second as a UTF-8 string
# `[<ET>,<BT>,<heater>,<fan>]`, possibly NUL padded.
#
# The roaster cannot absorb back-to-back BLE writes, thus writes are paced and
# a newer command of the same kind supersedes a not yet written older one.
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

import asyncio
import time
import logging
from math import floor
from collections.abc import Callable
from typing import Final, Any, TYPE_CHECKING

if TYPE_CHECKING:
    from bleak.backends.characteristic import BleakGATTCharacteristic # pylint: disable=unused-import

from artisanlib.ble_port import ClientBLE

_log: Final[logging.Logger] = logging.getLogger(__name__)


class Hamid_BLE(ClientBLE): # pylint: disable=invalid-name

    # Hamid H7/H7s BLE name prefix
    DEVICE_NAME_HAMID: Final[str] = 'MATCHBOX'

    # The device GATT layout is not fixed across firmware revisions; known
    # firmwares expose one of the common BLE-UART services. Candidates are
    # tried in rotation while unconnected; the notify/write characteristics
    # are discovered dynamically from the connected service.
    CANDIDATE_SERVICE_UUIDS: Final[tuple[str, ...]] = (
        '6e400001-b5a3-f393-e0a9-e50e24dcca9e', # Nordic UART Service (NUS)
        '0000ffe0-0000-1000-8000-00805f9b34fb', # HM-10/JDY style UART
        '0000fff0-0000-1000-8000-00805f9b34fb', # ISSC/BK style UART
    )

    HEARTBEAT_FREQUENCY: Final[float] = 5    # seconds between heartbeat() calls
    HEARTBEATS_PER_ROTATION: Final[int] = 3  # rotate candidate services while unconnected
    KEEPALIVE_IDLE: Final[float] = 20        # re-send fan value if no write for this many seconds
    WRITE_INTERVAL: Final[float] = 1         # minimum seconds between BLE writes

    def __init__(self,
                connected_handler:Callable[[], None]|None = None,
                disconnected_handler:Callable[[], None]|None = None) -> None:
        super().__init__()

        self._service_candidates:list[str] = list(self.CANDIDATE_SERVICE_UUIDS)
        self._register_candidates()
        self.set_heartbeat(self.HEARTBEAT_FREQUENCY)

        # handlers
        self.connected_handler:Callable[[], None]|None = connected_handler
        self.disconnected_handler:Callable[[], None]|None = disconnected_handler

        self.connected_state:bool = False
        self._unconnected_heartbeats:int = 0

        # readings (-1 if not available)
        self.ET:float = -1
        self.BT:float = -1
        self.heater:int = -1
        self.fan:int = -1

        # write pacing and per-kind supersede handling
        self._last_write:float = 0
        self._pending_writes:dict[str, asyncio.Task[None]] = {}
        self._pending_targets:dict[str, int] = {} # per kind target of an in-flight absolute set

    def _register_candidates(self) -> None:
        self.init_device_description()
        for service_uuid in self._service_candidates:
            self.add_device_description(service_uuid, self.DEVICE_NAME_HAMID)

    def clearData(self) -> None: # pylint: disable=invalid-name
        self.ET = -1
        self.BT = -1
        self.heater = -1
        self.fan = -1

    # getters polled from comm.py on sampling

    def getET(self) -> float: # pylint: disable=invalid-name
        return self.ET

    def getBT(self) -> float: # pylint: disable=invalid-name
        return self.BT

    def getFan(self) -> int: # pylint: disable=invalid-name
        return self.fan

    def getHeater(self) -> int: # pylint: disable=invalid-name
        return self.heater

    # sampling lifecycle

    def start_sampling(self) -> None:
        self.clearData()
        self.start(case_sensitive=False)

    def stop_sampling(self) -> None:
        for task in self._pending_writes.values():
            task.cancel()
        self._pending_writes = {}
        self._pending_targets = {}
        self.stop()

    # telemetry

    def notify_callback(self, _characteristic:Any, data:bytearray) -> None:
        if self._logging:
            _log.info('received: %s', data)
        try:
            data_str = bytes(data).decode('utf-8').replace('\x00', '').strip()
            if data_str.startswith('[') and data_str.endswith(']'):
                et_str, bt_str, heater_str, fan_str = data_str[1:-1].split(',')
                self.ET = float(et_str)
                self.BT = float(bt_str)
                self.heater = int(heater_str)
                self.fan = int(fan_str)
        except Exception as e: # pylint: disable=broad-except
            _log.debug('failed to decode telemetry %s: %s', data, e)

    # connection handling

    def on_connect(self) -> None:
        # firmware revisions differ in their GATT tables, thus the notify and
        # write characteristics are discovered from the connected service
        try:
            if self._ble_client is not None and self._connected_service_uuid is not None:
                notify_uuid:str|None = None
                write_uuid:str|None = None
                for service in self._ble_client.services:
                    if service.uuid.casefold() == self._connected_service_uuid.casefold():
                        for char in service.characteristics:
                            if notify_uuid is None and 'notify' in char.properties:
                                notify_uuid = char.uuid
                            if write_uuid is None and ('write' in char.properties or 'write-without-response' in char.properties):
                                write_uuid = char.uuid
                        break
                if notify_uuid is not None and write_uuid is not None:
                    self._notifications = {}
                    self._writers = {}
                    self.add_notify(notify_uuid, self.notify_callback)
                    self.add_write(self._connected_service_uuid, write_uuid)
                    _log.debug('discovered characteristics, notify: %s, write: %s', notify_uuid, write_uuid)
                else:
                    _log.error('connected service %s misses notify or write characteristic', self._connected_service_uuid)
        except Exception as e: # pylint: disable=broad-except
            _log.error(e)
        self.connected_state = True
        self._unconnected_heartbeats = 0
        if self.connected_handler is not None:
            self.connected_handler()

    def on_disconnect(self) -> None:
        self.connected_state = False
        self.clearData()
        if self.disconnected_handler is not None:
            self.disconnected_handler()

    def heartbeat(self) -> None:
        if self.connected_state:
            # an idle link is dropped by the roaster, thus we re-send the
            # current fan value which the device treats as a no-op
            if self.fan != -1 and time.time() - self._last_write > self.KEEPALIVE_IDLE:
                self.send_command('fan', self.fan)
        else:
            # while unconnected we rotate the candidate service descriptions as
            # scanning matches by name prefix and always yields the first
            # registered service, which the device might not offer
            self._unconnected_heartbeats += 1
            if self._unconnected_heartbeats >= self.HEARTBEATS_PER_ROTATION and len(self._service_candidates) > 1:
                self._unconnected_heartbeats = 0
                self._service_candidates = self._service_candidates[1:] + self._service_candidates[:1]
                self._register_candidates()
                _log.debug('rotated candidate services: %s', self._service_candidates)

    # command sending

    def _serial_command(self, target:str, value:float) -> tuple[str, str]|None:
        # returns the pacing kind and the serial command string, or None if invalid
        if target == 'fan':
            v = max(0, min(100, int(round(value))))
            self._pending_targets['fan'] = v
            return 'fan', f'IO3,{v}'
        if target == 'heater':
            v = max(0, min(100, int(round(value))))
            self._pending_targets['heater'] = v
            return 'heater', f'OT1,{v}'
        if target in {'fanstep', 'heaterstep'}:
            # relative steps of any size; based on the target of an in-flight
            # set if any (telemetry lags), else on the last telemetry value
            kind = 'fan' if target == 'fanstep' else 'heater'
            current = self._pending_targets.get(kind, self.fan if kind == 'fan' else self.heater)
            if current == -1:
                return None
            v = max(0, min(100, int(current) + int(round(value))))
            self._pending_targets[kind] = v
            return kind, (f'IO3,{v}' if kind == 'fan' else f'OT1,{v}')
        if target == 'pid':
            if value <= 0:
                return None
            return 'pid', f'PID,SV,{floor(value)}'
        simple:dict[str, tuple[str, str]] = {
            'fanup':      ('fan',    'IO3,up'),
            'fandown':    ('fan',    'IO3,down'),
            'heaterup':   ('heater', 'OT1,up'),
            'heaterdown': ('heater', 'OT1,down'),
            'pidon':      ('pid',    'PID,on'),
            'pidoff':     ('pid',    'PID,off'),
        }
        if target in simple:
            kind, command = simple[target]
            # a device-sized step invalidates the in-flight absolute target
            self._pending_targets.pop(kind, None)
            return kind, command
        return None

    async def _paced_write(self, kind:str, command:str) -> None:
        try:
            wait = self._last_write + self.WRITE_INTERVAL - time.time()
            if wait > 0:
                await asyncio.sleep(wait)
            # stamped before the write as a write cancelled mid-flight may
            # still have reached the device
            self._last_write = time.time()
            self.send((command + '\n').encode('ascii'), response=True)
        except asyncio.CancelledError:
            pass
        except Exception as e: # pylint: disable=broad-except
            _log.error('failed to write %s: %s', command, e)
        finally:
            task = self._pending_writes.get(kind)
            if task is not None and task is asyncio.current_task():
                del self._pending_writes[kind]

    def send_command(self, target:str, value:float = 0) -> None:
        # thread-safe; a newer command supersedes a pending one of the same kind
        res = self._serial_command(target.casefold().strip(), value)
        if res is None:
            _log.info('invalid command %s(%s)', target, value)
            return
        kind, command = res
        if self._async_loop_thread is None or not self.connected_state:
            _log.info('not connected; command %s dropped', command)
            return
        if self._logging:
            _log.info('send: %s', command)
        pending = self._pending_writes.get(kind)
        if pending is not None:
            pending.cancel()
        def schedule() -> None:
            self._pending_writes[kind] = asyncio.create_task(self._paced_write(kind, command))
        self._async_loop_thread.loop.call_soon_threadsafe(schedule)
