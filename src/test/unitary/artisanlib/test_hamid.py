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
from types import SimpleNamespace
from typing import Any

import pytest

from artisanlib import hamid
from artisanlib.hamid import Hamid_BLE, HAMID_SERVICE_UUID, HEARTBEAT_INTERVAL, WRITE_INTERVAL


class Roaster:
    """The driver connected to a minimal roaster that applies heater and fan commands."""

    def __init__(self, monkeypatch: pytest.MonkeyPatch) -> None:
        self.now = 1000.0
        self.online = True
        self.name: str|None = 'MATCHBOX_A1B2C3'
        self.sent: list[tuple[float, str]] = []
        self.lose = 0          # number of commands to drop without notice
        self.lose_next: set[str] = set() # commands to drop without notice once
        self.deaf = ''         # prefix of the commands that are always dropped without notice
        self.mute = False      # True to stop the telemetry
        self.fail = 0          # number of writes to fail
        self.delay = 0.0       # seconds until a command takes effect
        self.pending: list[tuple[float, str]] = []
        self.heater = 0
        self.fan = 50
        self.pid = False
        self.BT = 30.0
        self.messages: list[str] = []
        monkeypatch.setattr(hamid.libtime, 'monotonic', lambda: self.now)
        monkeypatch.setattr(hamid.libtime, 'sleep', self.run)
        monkeypatch.setattr(hamid, 'QApplication', SimpleNamespace(translate=lambda _context, text: text))
        self.driver = Hamid_BLE(message_handler=self.messages.append)
        monkeypatch.setattr(self.driver, 'connected', lambda: ((HAMID_SERVICE_UUID, self.name) if self.online else (None, None)))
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
        elif self.deaf and command.startswith(self.deaf):
            pass
        elif command in self.lose_next:
            self.lose_next.remove(command)
        else:
            self.pending.append((self.now + self.delay, command))
            self.apply()
        return True

    def apply(self) -> None:
        while self.pending and self.pending[0][0] <= self.now:
            self.execute(self.pending.pop(0)[1])

    def execute(self, command: str) -> None:
        if command.startswith('OT1,'):
            self.heater = int(command[4:])
        elif command.startswith('IO3,'):
            self.fan = int(command[4:])
        elif command == 'PID,ON':
            self.pid = True
        elif command == 'PID,OFF':
            self.pid = False
            self.heater = 0
        elif command.startswith('PID,SV,') and self.pid:
            self.heater = max(5, min(100, int(2 * (float(command[7:]) - self.BT)))) # computed only here, never 0
        if not self.pid and self.fan < 30:
            self.heater = 0

    def notify(self) -> None:
        self.driver.notify_callback(None, bytearray(f'#{self.BT:4.2f},{self.BT:4.2f},{self.heater},{self.fan};\n'.encode().ljust(64, b'\0'))) # type: ignore[arg-type]

    def run(self, seconds: float) -> None:
        end = self.now + seconds
        while self.now < end:
            self.now += HEARTBEAT_INTERVAL
            self.apply()
            if self.now % 1 == 0 and self.online and not self.mute:
                self.notify()
            self.driver.heartbeat()

    def disconnect(self) -> None:
        self.online = False
        self.driver.on_disconnect()

    def reconnect(self) -> None:
        self.online = True
        self.driver.on_connect()

    def power_cycle(self) -> None:
        self.disconnect()
        self.heater = 0
        self.fan = 0
        self.pid = False
        self.reconnect()

    @property
    def commands(self) -> list[str]:
        return [c for _, c in self.sent]

    def manual(self) -> None:
        # the PID,OFF of the first heater command is out of the way
        self.driver.send_msg('heater', 60)
        self.run(6)
        assert self.heater == 60
        self.sent.clear()

    def start_pid(self, target: float) -> None:
        self.driver.send_msg('pidon')
        self.driver.send_msg('pid', target)
        self.run(6)
        assert self.pid
        assert self.heater > 0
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


    def test_readings_turn_stale(self, roaster: Roaster) -> None:
        roaster.mute = True
        roaster.run(hamid.STALE_TIMEOUT - 1)
        assert roaster.driver.BT == 30
        roaster.run(2)
        d = roaster.driver
        assert (d.ET, d.BT, d.heater, d.fan) == (-1, -1, -1, -1)
        roaster.mute = False
        roaster.run(1)
        assert roaster.driver.BT == 30

    def test_nothing_is_sent_to_another_device(self, roaster: Roaster) -> None:
        roaster.disconnect()
        roaster.mute = True
        roaster.name = None # one offering the same service, but without a name
        roaster.reconnect()
        roaster.driver.send_msg('heater', 50)
        roaster.driver.send_msg('fan', 80)
        roaster.run(3)
        roaster.driver.notify_callback(None, bytearray(b'\xee\xb5\x01\x02')) # type: ignore[arg-type]
        roaster.run(3)
        assert roaster.driver.stop_sampling(True) # no heat was ever sent or reported
        assert roaster.sent == []

    def test_roaster_without_a_name_is_identified_by_its_telemetry(self, roaster: Roaster) -> None:
        roaster.name = None
        roaster.driver.send_msg('fan', 80)
        roaster.run(3)
        assert roaster.fan == 80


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
        assert roaster.messages == ['Hamid heater 70% not applied']

    def test_change_at_the_roaster_wins(self, roaster: Roaster) -> None:
        roaster.manual()
        roaster.lose = 1
        roaster.driver.send_msg('heater', 80)
        roaster.run(1)
        roaster.heater = 40 # adjusted by its knob
        roaster.run(20)
        assert roaster.commands == ['OT1,80']
        assert roaster.messages == []

    def test_heater_refused_by_the_roaster_on_low_fan(self, roaster: Roaster) -> None:
        roaster.driver.send_msg('fan', 0)
        roaster.driver.send_msg('heater', 60)
        roaster.run(15)
        assert roaster.heater == 0
        assert roaster.messages == ['Hamid heater needs the fan at 30% or above']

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
        roaster.run(4)
        assert roaster.commands == ['OT1,0', 'PID,ON', 'PID,SV,150.3']
        roaster.driver.send_msg('pid', hamid.MAX_SV + 1)
        roaster.driver.send_msg('pid', -1)
        roaster.driver.send_msg('pidon') # is running already
        roaster.run(5)
        assert set(roaster.commands[3:]) == {'PID,SV,150.3'}

    def test_last_target_is_repeated(self, roaster: Roaster) -> None:
        roaster.start_pid(60)
        roaster.BT = 59 # the roaster PID computes the heater only as it receives a target
        roaster.run(3)
        assert roaster.heater == 5
        times = [t for t, c in roaster.sent if c == 'PID,SV,60.0']
        assert all(1.5 <= t2 - t1 <= 2.5 for t1, t2 in zip(times, times[1:], strict=False))

    def test_fan_command_gets_through_continued_targets(self, roaster: Roaster) -> None:
        roaster.start_pid(100)
        for t in range(6):
            roaster.driver.send_msg('pid', 100 + t)
            roaster.driver.send_msg('fan', 60 + t)
            roaster.run(1)
        assert roaster.fan > 60
        assert 'PID,SV,104.0' in roaster.commands

    def test_waits_for_heater_off(self, roaster: Roaster) -> None:
        roaster.manual()
        roaster.lose_next = {'OT1,0'}
        roaster.driver.send_msg('pidon')
        roaster.driver.send_msg('pid', 100)
        roaster.run(8)
        assert roaster.commands[:4] == ['OT1,0', 'OT1,0', 'PID,ON', 'PID,SV,100.0']

    def test_lost_start_is_repeated(self, roaster: Roaster) -> None:
        roaster.manual()
        roaster.lose_next = {'PID,ON'}
        roaster.driver.send_msg('pidon')
        for _ in range(3):
            roaster.driver.send_msg('pid', 100)
            roaster.run(1)
        assert roaster.heater == 0
        roaster.run(6)
        assert roaster.commands.count('PID,ON') == 2
        assert roaster.heater > 0

    def test_lost_start_leaves_the_heater_off(self, roaster: Roaster) -> None:
        roaster.manual()
        roaster.deaf = 'PID,ON'
        roaster.driver.send_msg('pidon')
        roaster.driver.send_msg('pid', 100)
        roaster.run(20)
        assert roaster.commands.count('PID,ON') == hamid.MAX_ATTEMPTS
        assert roaster.heater == 0
        assert roaster.messages == ['Hamid PID not started']

    def test_restarted_if_the_heater_is_off(self, roaster: Roaster) -> None:
        roaster.start_pid(100)
        roaster.power_cycle()
        roaster.fan = 50
        roaster.run(3)
        roaster.sent.clear()
        roaster.driver.send_msg('pidon')
        roaster.driver.send_msg('pid', 100)
        roaster.run(5)
        assert roaster.commands[:3] == ['OT1,0', 'PID,ON', 'PID,SV,100.0']
        assert roaster.heater > 0

    def test_fan_minimum(self, roaster: Roaster) -> None:
        roaster.fan = 0
        roaster.notify()
        roaster.driver.send_msg('pidon')
        roaster.driver.send_msg('pid', 100)
        roaster.run(5)
        assert roaster.commands[:3] == ['OT1,0', 'IO3,30', 'PID,ON']
        roaster.driver.send_msg('fan', 0)
        roaster.run(3)
        assert roaster.fan == 30
        roaster.fan = 25 # by someone else
        roaster.run(5)
        assert roaster.fan == 30

    def test_fan_minimum_before_the_first_target(self, roaster: Roaster) -> None:
        roaster.driver.send_msg('pidon')
        roaster.run(4)
        assert roaster.pid
        assert roaster.heater == 0
        roaster.driver.send_msg('fan', 0)
        roaster.run(3)
        assert roaster.fan == 30

    def test_not_started_without_fan(self, roaster: Roaster) -> None:
        roaster.fan = 0
        roaster.notify()
        roaster.deaf = 'IO3'
        roaster.driver.send_msg('pidon')
        roaster.driver.send_msg('pid', 100)
        roaster.run(20)
        assert 'PID,ON' not in roaster.commands
        assert roaster.messages[-1] == 'Hamid PID not started'

    def test_fan_minimum_with_unnoticed_pid(self, roaster: Roaster) -> None:
        roaster.pid = True # turned on by someone else
        roaster.heater = 60
        roaster.driver.send_msg('fan', 0)
        roaster.run(6)
        assert roaster.commands == ['IO3,0', 'IO3,30']
        assert (roaster.heater, roaster.fan) == (60, 30)

    def test_fan_minimum_after_lost_pid_off(self, roaster: Roaster) -> None:
        roaster.start_pid(100)
        roaster.lose_next = {'PID,OFF'}
        roaster.driver.send_msg('heater', 50)
        roaster.run(5)
        assert roaster.pid
        assert roaster.heater == 50
        roaster.driver.send_msg('fan', 0)
        roaster.run(6)
        assert roaster.fan == 30

    def test_fan_is_not_raised_after_the_pid_ended_by_itself(self, roaster: Roaster) -> None:
        roaster.start_pid(100)
        roaster.power_cycle()
        roaster.run(10)
        assert (roaster.heater, roaster.fan) == (0, 0)
        roaster.driver.send_msg('fan', 80)
        roaster.run(4)
        roaster.driver.send_msg('fan', 0)
        roaster.run(6)
        assert roaster.fan == 0

    @pytest.mark.parametrize('lose', [0, 1, 2])
    def test_heat_off_holds_against_continued_targets(self, roaster: Roaster, lose: int) -> None:
        roaster.start_pid(100)
        roaster.driver.send_msg('pid', 200)
        roaster.lose = lose
        roaster.driver.send_msg('heater', 0)
        for _ in range(15): # Artisan goes on sending a target on every sampling
            roaster.driver.send_msg('pid', 200)
            roaster.run(1)
        assert roaster.commands[:2] == ['OT1,0', 'PID,OFF']
        assert not any(c.startswith('PID,SV') for c in roaster.commands)
        assert roaster.heater == 0

    def test_heater_command_ends_pid(self, roaster: Roaster) -> None:
        roaster.start_pid(100)
        roaster.driver.send_msg('pid', 150)
        roaster.driver.send_msg('heater', 40)
        roaster.run(5)
        assert roaster.commands == ['PID,OFF', 'OT1,40']
        roaster.sent.clear()
        roaster.driver.send_msg('pidon')
        roaster.driver.send_msg('heater', 45)
        roaster.run(5)
        assert roaster.commands == ['PID,OFF', 'OT1,45']

    def test_target_is_kept_up_across_a_disconnect(self, roaster: Roaster) -> None:
        roaster.start_pid(100)
        roaster.disconnect()
        roaster.driver.send_msg('pid', 90)
        roaster.run(5)
        roaster.reconnect()
        roaster.run(4)
        assert set(roaster.commands) == {'PID,SV,90.0'}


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

    def test_gets_ahead_of_a_failing_fan_command(self, roaster: Roaster, monkeypatch: pytest.MonkeyPatch) -> None:
        roaster.manual()
        def send(message: bytes, response: bool = False) -> bool:
            if message.startswith(b'IO3'):
                roaster.driver.send_msg('heater', 0) # requested during the write
                return False
            return roaster.write(message, response)
        monkeypatch.setattr(roaster.driver, 'send', send)
        roaster.driver.send_msg('fan', 80)
        roaster.run(2)
        assert roaster.commands == ['OT1,0']

    def test_on_high_temperature(self, roaster: Roaster) -> None:
        roaster.manual()
        roaster.BT = 260
        roaster.notify() # a single one could be a glitch
        roaster.driver.heartbeat()
        assert roaster.sent == []
        roaster.run(3)
        assert roaster.heater == 0
        roaster.driver.send_msg('heater', 50)
        roaster.driver.send_msg('pidon')
        roaster.run(5)
        assert roaster.commands == ['OT1,0']
        assert roaster.messages == ['Hamid BT too high, heater turned off'] # not repeated on every command
        roaster.BT = 200
        roaster.run(2)
        assert roaster.commands == ['OT1,0'] # stays off
        roaster.driver.send_msg('heater', 50)
        roaster.run(3)
        assert roaster.heater == 50

    def test_on_high_temperature_ends_pid(self, roaster: Roaster) -> None:
        roaster.start_pid(240)
        roaster.BT = 260
        for _ in range(10):
            roaster.driver.send_msg('pid', 240)
            roaster.run(1)
        assert roaster.heater == 0
        assert not roaster.pid

    @pytest.mark.parametrize('requested,expected', [(30, 30), (80, 60)])
    def test_only_a_reduction_survives_a_disconnect(self, roaster: Roaster, requested: int, expected: int) -> None:
        roaster.manual()
        roaster.disconnect()
        roaster.driver.send_msg('heater', 10)
        roaster.driver.send_msg('heater', requested)
        assert roaster.messages == ['Hamid not connected']
        roaster.run(5)
        roaster.reconnect()
        roaster.run(5)
        assert roaster.heater == expected

    def test_heater_command_while_disconnected_ends_pid(self, roaster: Roaster) -> None:
        roaster.start_pid(100)
        heater = roaster.heater
        roaster.disconnect()
        roaster.driver.send_msg('heater', heater + 10)
        roaster.reconnect()
        roaster.run(5)
        assert not roaster.pid
        assert roaster.heater == heater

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

    @pytest.mark.parametrize('command', ['heater', 'pidoff'])
    @pytest.mark.parametrize('wait', [0, 0.25, 0.5, 0.75, 1, 1.25, 1.5, 1.75, 2, 2.5, 3])
    def test_holds_against_continued_targets_across_a_disconnect(self, roaster: Roaster, command: str, wait: float) -> None:
        roaster.start_pid(100)
        roaster.driver.send_msg(command)
        roaster.run(wait) # the heater might be confirmed as off already, but PID,OFF not sent yet
        roaster.disconnect()
        roaster.driver.send_msg('pid', 200)
        roaster.run(2)
        roaster.reconnect()
        for _ in range(10):
            roaster.driver.send_msg('pid', 200)
            roaster.run(1)
        assert roaster.heater == 0
        assert not roaster.pid

    def test_does_not_wait_for_telemetry_after_a_disconnect(self, roaster: Roaster) -> None:
        roaster.manual()
        roaster.disconnect()
        roaster.driver.send_msg('heater', 0)
        roaster.mute = True
        roaster.reconnect()
        roaster.run(2)
        assert roaster.heater == 0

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

    @pytest.mark.parametrize('command', ['heater', 'pidon'])
    def test_stop_without_recording_turns_off_heat_set_from_artisan(self, roaster: Roaster, command: str) -> None:
        if command == 'pidon':
            roaster.start_pid(100)
        else:
            roaster.manual()
        assert roaster.driver.stop_sampling(False)
        assert roaster.heater == 0
        assert ('PID,OFF' in roaster.commands) == (command == 'pidon')

    @pytest.mark.parametrize('wait', [0, 0.25, 0.5, 0.75, 1, 1.25, 1.5, 1.75, 2, 2.5, 3, 4, 5])
    @pytest.mark.parametrize('lose', ['', 'OT1,0', 'PID,OFF'])
    def test_stop_right_after_starting_pid(self, roaster: Roaster, wait: float, lose: str) -> None:
        roaster.driver.send_msg('pidon')
        roaster.driver.send_msg('pid', 100)
        roaster.run(wait)
        roaster.lose_next = {lose}
        assert roaster.driver.stop_sampling(False)
        roaster.run(0.5)
        assert roaster.heater == 0

    @pytest.mark.parametrize('recording', [True, False])
    @pytest.mark.parametrize('delay', [0, 0.25])
    @pytest.mark.parametrize('wait', [0, 0.25, 0.5, 0.75, 1, 1.25])
    def test_stop_right_after_heating_up(self, roaster: Roaster, recording: bool, delay: float, wait: float) -> None:
        roaster.manual()
        roaster.driver.send_msg('heater', 0)
        roaster.run(4)
        assert roaster.heater == 0
        roaster.delay = delay
        roaster.driver.send_msg('heater', 60)
        roaster.run(wait) # the last reading might still report the heater as being off
        assert roaster.driver.stop_sampling(recording)
        roaster.run(0.5)
        assert roaster.heater == 0

    def test_stop_reports_unconfirmed_heat_off(self, roaster: Roaster) -> None:
        roaster.manual()
        roaster.driver.send_msg('heater', 0)
        roaster.run(4)
        roaster.driver.send_msg('heater', 60)
        roaster.run(0.25)
        roaster.lose = 10
        assert not roaster.driver.stop_sampling(True)
        assert roaster.heater == 60

    def test_old_reading_does_not_confirm_heat_off(self, roaster: Roaster) -> None:
        roaster.manual()
        roaster.driver.send_msg('heater', 0)
        roaster.run(4)
        roaster.driver.send_msg('heater', 60)
        roaster.run(0.25)
        assert roaster.heater == 60
        roaster.lose = 1
        roaster.driver.send_msg('heater', 0)
        roaster.run(8)
        assert roaster.heater == 0

    def test_stop_reports_heat_set_right_before_a_disconnect(self, roaster: Roaster) -> None:
        roaster.manual()
        roaster.driver.send_msg('heater', 0)
        roaster.run(4)
        roaster.driver.send_msg('heater', 60)
        roaster.run(0.25)
        assert roaster.heater == 60
        roaster.disconnect()
        assert not roaster.driver.stop_sampling(True)

    def test_stop_reports_heat_left_on_after_repeated_disconnects(self, roaster: Roaster) -> None:
        roaster.manual()
        roaster.disconnect()
        roaster.reconnect()
        roaster.disconnect() # before the first reading
        assert not roaster.driver.stop_sampling(True)

    def test_stop_reports_heat_left_on_by_a_silent_connection(self, roaster: Roaster, monkeypatch: pytest.MonkeyPatch) -> None:
        roaster.manual()
        monkeypatch.setattr(roaster.driver, '_disconnect', roaster.disconnect)
        roaster.now += hamid.TELEMETRY_TIMEOUT + 1
        roaster.driver.heartbeat()
        assert not roaster.online
        assert not roaster.driver.stop_sampling(True)

    @pytest.mark.parametrize('wait', [0.25, 1.5])
    def test_stop_reports_heat_left_on_without_telemetry(self, roaster: Roaster, wait: float) -> None:
        roaster.driver.send_msg('heater', 60)
        roaster.run(1.25) # PID,OFF and OT1,60 written
        assert roaster.heater == 60
        roaster.mute = True
        roaster.run(wait)
        assert not roaster.driver.stop_sampling(True) # turned off, but not reported
        assert roaster.heater == 0

    def test_stop_reports_heat_left_on_by_the_pid(self, roaster: Roaster) -> None:
        roaster.start_pid(100)
        roaster.disconnect()
        assert not roaster.driver.stop_sampling(True)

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
    pid = config['ArduinoPID']
    assert pid['pidOffDROP'] == 'true' # otherwise the Artisan PID turns the heater on again after DROP
    assert (pid['invertControl'], pid['dutyMin'], pid['dutyMax'], pid['positiveTargetRangeLimit']) == ('false', '0', '100', 'false')
    assert not any(int(v) for v in config['Quantifiers']['eventquantifieraction'].split(', ')) # readings are not echoed as commands
    buttons = config['ExtraEventButtons']
    assert len({len(v.split(',')) for k, v in buttons.items() if k in {
        'extraeventbuttoncolor', 'extraeventbuttontextcolor', 'extraeventsactions', 'extraeventslabels',
        'extraeventsdescriptions', 'extraeventstypes', 'extraeventsvalues', 'extraeventsvisibility'}}) == 1
