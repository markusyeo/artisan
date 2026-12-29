"""Unit tests for artisanlib.hamid module.

This module tests the Hamid H7/H7s roaster BLE driver, including:
- telemetry decoding, incl. cut off messages and readings of broken probes
- write pacing, replacement of waiting commands and their order
- verification of heater and fan commands against the telemetry
- the rules that keep the heater safe: fan minimum under the roaster PID, turning the heat off
  across a lost connection, and on stopping
- the machine setup file

The driver is run without a BLE stack: connected() and send() are replaced, the clock is
advanced by hand, and heartbeat() is called as ClientBLE would do.
"""

import configparser
import pathlib
from typing import Any

import pytest

from artisanlib import hamid
from artisanlib.hamid import Hamid_BLE, HAMID_SERVICE_UUID, HEARTBEAT_INTERVAL, WRITE_INTERVAL


class Roaster:
    """The driver connected to a minimal roaster that applies heater and fan commands."""

    def __init__(self, monkeypatch: pytest.MonkeyPatch) -> None:
        self.now = 1000.0
        self.online = True
        self.sent: list[tuple[float, str]] = []
        self.lose = 0          # number of commands to drop without notice
        self.fail = 0          # number of writes to fail
        self.heater = 0
        self.fan = 50
        self.BT = 30.0
        monkeypatch.setattr(hamid.libtime, 'monotonic', lambda: self.now)
        monkeypatch.setattr(hamid.libtime, 'sleep', self.run)
        self.driver = Hamid_BLE()
        monkeypatch.setattr(self.driver, 'connected', lambda: ((HAMID_SERVICE_UUID, 'MATCHBOX_A1B2C3') if self.online else (None, None)))
        monkeypatch.setattr(self.driver, 'send', self.write)
        monkeypatch.setattr(self.driver, 'stop', lambda: None)
        self.driver.on_connect()
        self.notify()

    def write(self, message: bytes, response: bool = False, **_kwargs: Any) -> bool:
        assert response             # the characteristic accepts only writes with response
        assert message.endswith(b'\n') # the roaster ignores commands that are not terminated
        assert len(message) <= 20   # has to fit into one write
        if self.fail:
            self.fail -= 1
            return False
        command = message.decode('ascii').strip()
        self.sent.append((self.now, command))
        if self.lose:
            self.lose -= 1
        elif command.startswith('OT1,'):
            self.heater = int(command[4:])
        elif command.startswith('IO3,'):
            self.fan = int(command[4:])
        elif command == 'PID,OFF':
            self.heater = 0
        return True

    def notify(self) -> None:
        self.driver.notify_callback(None, bytearray(f'#{self.BT:4.2f},{self.BT:4.2f},{self.heater},{self.fan};\n'.encode().ljust(64, b'\0'))) # type: ignore[arg-type]

    def run(self, seconds: float) -> None:
        end = self.now + seconds
        while self.now < end:
            self.now += HEARTBEAT_INTERVAL
            if self.now % 1 == 0 and self.online:
                self.notify()
            self.driver.heartbeat()

    def disconnect(self) -> None:
        self.online = False
        self.driver.on_disconnect()

    def reconnect(self) -> None:
        self.online = True
        self.driver.on_connect()

    @property
    def commands(self) -> list[str]:
        return [c for _, c in self.sent]

    def manual(self) -> None:
        # the PID,OFF of the first heater command is out of the way
        self.driver.send_msg('heater', 60)
        self.run(6)
        assert self.heater == 60
        self.sent.clear()


@pytest.fixture
def roaster(monkeypatch: pytest.MonkeyPatch) -> Roaster:
    return Roaster(monkeypatch)


class TestTelemetry:

    def notify(self, driver: Hamid_BLE, data: bytes) -> None:
        driver.notify_callback(None, bytearray(data)) # type: ignore[arg-type]

    def test_readings(self, roaster: Roaster) -> None:
        self.notify(roaster.driver, b'#201.53,188.07,72,55;\n' + b'\0' * 42)
        d = roaster.driver
        assert (d.ET, d.BT, d.heater, d.fan) == (201.53, 188.07, 72, 55)

    @pytest.mark.parametrize('data', [
        b'#201.53,188.07,100,1',    # cut off by a small MTU, the fan is at 100
        b'#201.53,188.07,72;\n',
        b'#201.53,abc,72,55;\n',
        b'\xff\xfe', b''])
    def test_invalid_messages_are_ignored(self, roaster: Roaster, data: bytes) -> None:
        self.notify(roaster.driver, data)
        d = roaster.driver
        assert (d.ET, d.BT, d.heater, d.fan) == (30, 30, 0, 50)

    @pytest.mark.parametrize('reading', [b'4036.12', b'-263.00', b'nan'])
    def test_broken_probe(self, roaster: Roaster, reading: bytes) -> None:
        self.notify(roaster.driver, b'#201.53,' + reading + b',72,55;\n')
        assert roaster.driver.ET == 201.53
        assert roaster.driver.BT == -1

    def test_silent_connection_is_rebuilt(self, roaster: Roaster, monkeypatch: pytest.MonkeyPatch) -> None:
        dropped: list[bool] = []
        monkeypatch.setattr(roaster.driver, '_disconnect', lambda: dropped.append(True))
        roaster.now += hamid.TELEMETRY_TIMEOUT + 1
        roaster.driver.heartbeat()
        assert dropped == [True]
        assert roaster.driver.BT == -1


class TestCommands:

    def test_nothing_is_sent_unasked(self, roaster: Roaster) -> None:
        roaster.run(120)
        assert roaster.sent == []

    def test_paced_and_replaced(self, roaster: Roaster) -> None:
        roaster.manual()
        for v in (61, 65, 70):
            roaster.driver.send_msg('heater', v)
        roaster.driver.send_msg('fan', 80)
        roaster.run(5)
        assert roaster.commands == ['OT1,70', 'IO3,80']
        assert roaster.sent[1][0] - roaster.sent[0][0] >= WRITE_INTERVAL

    def test_first_heater_command_ensures_manual_mode(self, roaster: Roaster) -> None:
        roaster.driver.send_msg('heater', 60)
        roaster.run(5)
        roaster.driver.send_msg('heater', 65)
        roaster.run(5)
        assert roaster.commands == ['PID,OFF', 'OT1,60', 'OT1,65']

    @pytest.mark.parametrize('value,expected', [(-5, 0), (0, 0), (1, 25), (24, 25), (25, 25), (49.6, 50), (130, 100)])
    def test_fan_range(self, roaster: Roaster, value: float, expected: int) -> None:
        roaster.driver.send_msg('fan', value)
        roaster.run(3)
        assert roaster.commands == [f'IO3,{expected}']

    def test_lost_command_is_repeated_once(self, roaster: Roaster) -> None:
        roaster.manual()
        roaster.lose = 1
        roaster.driver.send_msg('heater', 80)
        roaster.run(20)
        assert roaster.commands == ['OT1,80'] * 2
        assert roaster.heater == 80
        roaster.lose = 10
        roaster.driver.send_msg('heater', 70)
        roaster.run(20)
        assert roaster.commands[2:] == ['OT1,70'] * 2

    def test_change_at_the_roaster_wins(self, roaster: Roaster) -> None:
        roaster.manual()
        roaster.lose = 1
        roaster.driver.send_msg('heater', 80)
        roaster.run(1)
        roaster.heater = 40 # adjusted by its knob
        roaster.run(20)
        assert roaster.commands == ['OT1,80']

    def test_failed_write_keeps_the_order(self, roaster: Roaster) -> None:
        roaster.fail = 1
        roaster.driver.send_msg('heater', 60)
        roaster.run(6)
        assert roaster.commands == ['PID,OFF', 'OT1,60'] # a late PID,OFF would turn the heater off
        assert roaster.heater == 60

    def test_exception_on_write_does_not_escape(self, roaster: Roaster, monkeypatch: pytest.MonkeyPatch) -> None:
        def send(*_args: Any, **_kwargs: Any) -> bool:
            raise OSError('link lost')
        monkeypatch.setattr(roaster.driver, 'send', send)
        roaster.driver.send_msg('fan', 60)
        roaster.run(3)

    def test_unknown_command(self, roaster: Roaster) -> None:
        roaster.driver.send_msg('turbo', 1)
        roaster.run(3)
        assert roaster.sent == []


class TestRoasterPID:

    def test_start_and_target(self, roaster: Roaster) -> None:
        roaster.driver.send_msg('pid', 150) # ignored while the PID is off
        roaster.run(3)
        assert roaster.sent == []
        roaster.driver.send_msg('pidon')
        roaster.driver.send_msg('pid', 150.26)
        roaster.run(3)
        assert roaster.commands == ['PID,ON', 'PID,SV,150.3']
        roaster.driver.send_msg('pid', hamid.MAX_SV + 1)
        roaster.driver.send_msg('pid', -1)
        roaster.run(3)
        assert len(roaster.sent) == 2

    def test_fan_minimum(self, roaster: Roaster) -> None:
        roaster.fan = 0
        roaster.notify()
        roaster.driver.send_msg('pidon')
        roaster.run(3)
        assert roaster.commands == ['IO3,30', 'PID,ON']
        roaster.driver.send_msg('fan', 0)
        roaster.run(3)
        assert roaster.fan == 30
        roaster.fan = 25 # by someone else
        roaster.run(4)
        assert roaster.fan == 30

    @pytest.mark.parametrize('lose', [0, 1, 2])
    def test_heat_off_holds_against_continued_targets(self, roaster: Roaster, lose: int) -> None:
        roaster.driver.send_msg('pidon')
        roaster.run(3)
        roaster.heater = 70
        roaster.notify()
        roaster.driver.send_msg('pid', 200)
        roaster.lose = lose
        roaster.driver.send_msg('heater', 0)
        for _ in range(15): # Artisan goes on sending a target on every sampling
            roaster.driver.send_msg('pid', 200)
            roaster.run(1)
        assert roaster.commands[1:3] == ['OT1,0', 'PID,OFF']
        assert not any(c.startswith('PID,SV') for c in roaster.commands)
        assert roaster.heater == 0

    def test_heater_command_ends_pid(self, roaster: Roaster) -> None:
        roaster.driver.send_msg('pidon')
        roaster.run(3)
        roaster.driver.send_msg('pid', 150)
        roaster.driver.send_msg('heater', 40)
        roaster.run(5)
        assert roaster.commands == ['PID,ON', 'PID,OFF', 'OT1,40']


class TestHeatOff:

    @pytest.mark.parametrize('command', ['heater', 'pidoff'])
    def test_comes_first_and_is_repeated(self, roaster: Roaster, command: str) -> None:
        roaster.manual()
        roaster.driver.send_msg('fan', 80)
        roaster.lose = 4
        roaster.driver.send_msg(command)
        roaster.run(30)
        assert roaster.commands[0] == 'OT1,0'
        assert roaster.commands.count('OT1,0') > hamid.MAX_ATTEMPTS
        assert roaster.heater == 0
        n = len(roaster.sent)
        roaster.heater = 30 # turned up at the roaster later on
        roaster.run(30)
        assert len(roaster.sent) == n

    def test_only_heat_off_survives_a_disconnect(self, roaster: Roaster) -> None:
        roaster.manual()
        roaster.driver.send_msg('heater', 90)
        roaster.disconnect()
        roaster.driver.send_msg('fan', 90)
        roaster.run(10)
        roaster.reconnect()
        roaster.run(10)
        assert roaster.sent == []
        roaster.disconnect()
        roaster.driver.send_msg('heater', 0)
        roaster.reconnect()
        roaster.run(3)
        assert roaster.commands == ['OT1,0', 'PID,OFF']

    def test_heat_off_in_flight_survives_a_disconnect(self, roaster: Roaster) -> None:
        roaster.manual()
        roaster.lose = 1
        roaster.driver.send_msg('heater', 0)
        roaster.run(1)
        roaster.disconnect()
        roaster.reconnect()
        roaster.run(3)
        assert roaster.heater == 0

    def test_stop_while_recording(self, roaster: Roaster) -> None:
        roaster.manual()
        assert roaster.driver.stop_sampling(True)
        assert roaster.heater == 0

    def test_stop_without_recording_keeps_heat_set_at_the_roaster(self, roaster: Roaster) -> None:
        roaster.heater = 60
        roaster.run(2)
        assert roaster.driver.stop_sampling(False)
        assert roaster.sent == []

    @pytest.mark.parametrize('command', [('heater', 30), ('pidon', 0)])
    def test_stop_without_recording_turns_off_heat_set_from_artisan(self, roaster: Roaster, command: tuple[str, float]) -> None:
        roaster.driver.send_msg(*command)
        roaster.run(5)
        roaster.heater = 30 # with PID,ON the roaster controls the heater itself
        roaster.run(2)
        roaster.sent.clear()
        assert roaster.driver.stop_sampling(False)
        assert roaster.heater == 0
        assert ('PID,OFF' in roaster.commands) == (command[0] == 'pidon')

    def test_stop_reports_heat_left_on(self, roaster: Roaster) -> None:
        roaster.manual()
        roaster.disconnect()
        assert not roaster.driver.stop_sampling(True)

    def test_stop_disconnected_with_heat_off(self, roaster: Roaster) -> None:
        roaster.disconnect()
        assert roaster.driver.stop_sampling(True)


def test_machine_setup() -> None:
    aset = pathlib.Path(__file__).parents[3] / 'includes' / 'Machines' / 'Hamid' / 'H7.aset'
    config = configparser.RawConfigParser()
    config.optionxform = str # type: ignore[assignment,method-assign]
    config.read(aset)
    assert config['Device']['id'] == '212'
    assert config['DefaultButtons']['buttonactionstrings'].split(', ')[6].startswith('"hamid(heater,0)"') # DROP
    buttons = config['ExtraEventButtons']
    assert len({len(v.split(',')) for k, v in buttons.items() if k in {
        'extraeventbuttoncolor', 'extraeventbuttontextcolor', 'extraeventsactions', 'extraeventslabels',
        'extraeventsdescriptions', 'extraeventstypes', 'extraeventsvalues', 'extraeventsvisibility'}}) == 1
