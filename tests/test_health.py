# Copyright 2026 Enactic, Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Tests for the encoder error and stream health reporting."""

from dora_openarm_ker.main import (
    CHANNEL_NAMES,
    EncoderErrorMonitor,
    StreamWatchdog,
    error_mask_of,
)


def test_channel_names_follow_the_stream_order():
    """ch1-8 are the right arm, ch9-16 the left arm, gripper last."""
    assert len(CHANNEL_NAMES) == 16
    assert CHANNEL_NAMES[0] == "right_joint1"
    assert CHANNEL_NAMES[7] == "right_gripper"
    assert CHANNEL_NAMES[8] == "left_joint1"
    assert CHANNEL_NAMES[15] == "left_gripper"


def test_error_mask_from_firmware_2_1():
    """The "error_mask" field is used as is."""
    assert error_mask_of({"error_mask": 0b101}) == 0b101


def test_error_mask_from_firmware_2_0():
    """The "errors" list of firmware 2.0.0 is packed into a mask."""
    errors = [False] * 16
    errors[2] = True
    errors[15] = True
    assert error_mask_of({"errors": errors}) == (1 << 2) | (1 << 15)


def test_error_mask_prefers_error_mask():
    """When both fields exist, "error_mask" wins."""
    assert error_mask_of({"error_mask": 1, "errors": [False, True]}) == 1


def test_error_mask_without_fields():
    """A frame without error flags gives None."""
    assert error_mask_of({"angles": [0.0] * 16}) is None


def test_monitor_is_quiet_while_healthy():
    """No message while no channel is in error."""
    monitor = EncoderErrorMonitor()
    assert monitor.update(0, 0.0) == []
    assert monitor.update(0, 1.0) == []


def test_monitor_reports_a_new_error_once():
    """An error is reported when it starts, not on every frame."""
    monitor = EncoderErrorMonitor()
    messages = monitor.update(1 << 2, 0.0)
    assert len(messages) == 1
    assert "right_joint3 (ch3)" in messages[0]
    assert "up to ch3" in messages[0]
    assert monitor.update(1 << 2, 0.001) == []


def test_monitor_points_at_the_first_channel_of_the_chain():
    """With several channels in error, the hint names the first one."""
    monitor = EncoderErrorMonitor()
    mask = sum(1 << i for i in range(4, 16))
    (message,) = monitor.update(mask, 0.0)
    assert "up to ch5" in message
    assert "left_gripper (ch16)" in message


def test_monitor_reports_recovery_with_duration():
    """A recovery is reported with how long the channel was in error."""
    monitor = EncoderErrorMonitor()
    monitor.update(1 << 8, 1.0)
    (message,) = monitor.update(0, 2.5)
    assert "Answering again: left_joint1 (ch9) after 1.50s" in message
    assert monitor.update(0, 3.0) == []


def test_monitor_reports_partial_changes():
    """Channels that recover and channels that fail are reported separately."""
    monitor = EncoderErrorMonitor()
    monitor.update(1 << 0, 0.0)
    messages = monitor.update(1 << 1, 1.0)
    assert len(messages) == 2
    assert "Answering again: right_joint1 (ch1)" in messages[0]
    assert "No answer from: right_joint2 (ch2)" in messages[1]


def test_watchdog_waits_for_the_first_frame():
    """Nothing is reported before the stream has started."""
    watchdog = StreamWatchdog(timeout=0.2)
    assert watchdog.idle(10.0) is None


def test_watchdog_tolerates_short_gaps():
    """A gap shorter than the timeout is normal USB batching."""
    watchdog = StreamWatchdog(timeout=0.2)
    assert watchdog.frame(0.0) is None
    assert watchdog.idle(0.1) is None
    assert watchdog.frame(0.15) is None


def test_watchdog_reports_a_stop_once_and_the_restart():
    """A stop is reported once, and the restart with the stop's length."""
    watchdog = StreamWatchdog(timeout=0.2)
    watchdog.frame(0.0)
    message = watchdog.idle(0.3)
    assert message is not None
    assert "No frame for 0.3s" in message
    assert "press START" in message
    assert watchdog.idle(0.5) is None
    message = watchdog.frame(2.0)
    assert message is not None
    assert "2.0s" in message
    assert watchdog.frame(2.001) is None
