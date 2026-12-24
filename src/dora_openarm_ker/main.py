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

"""dora-rs node for leader OpenArm KER."""

import argparse
import json
import time
import dora
import pyarrow as pa
import numpy as np
from numpy.typing import ArrayLike
from openarm_ker.ker_stream import KERStream, CMD_STANDBY, CMD_STREAM

QPOS_TYPE = pa.struct([("qpos", pa.list_(pa.float32()))])


def build_qpos_output(qpos: np.ndarray) -> pa.Array:
    """Wrap a qpos array as a length-1 StructArray: [{"qpos": [...]}]."""
    return pa.array([{"qpos": qpos}], type=QPOS_TYPE)


# ==============================================================================
# Filters & Math Utilities
# ==============================================================================
def map_range(x, in_min, in_max, out_min, out_max):
    """Map a value from one range to another, with clipping."""
    if in_max == in_min:
        return out_min
    x = max(min(x, in_max), in_min) if in_min < in_max else max(min(x, in_min), in_max)
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min


class OnlineHampelFilter:
    """Real-time Hampel filter to eliminate hardware spikes with zero phase delay."""

    def __init__(self, window_size=5, n_sigmas=3.0, min_threshold=5.0):
        """Initialize the Hampel filter parameters and historical buffer."""
        self.window_size = window_size
        self.n_sigmas = n_sigmas
        self.min_threshold = min_threshold
        self.scale_factor = 1.4826
        self.history = None

    def process(self, current_values: list[float]) -> list[float]:
        """Process streaming multi-channel data to detect and suppress sudden spikes."""
        curr = np.array(current_values, dtype=np.float64)

        if self.history is None:
            self.history = np.tile(curr, (self.window_size, 1))
            return current_values

        medians = np.median(self.history, axis=0)
        mads = np.median(np.abs(self.history - medians), axis=0)

        thresholds = np.maximum(
            self.n_sigmas * self.scale_factor * mads, self.min_threshold
        )

        is_outlier = np.abs(curr - medians) > thresholds
        if np.any(is_outlier):
            for idx in np.where(is_outlier)[0]:
                print(
                    f"[KER Filter] Spike suppressed at J{idx + 1}! Raw: {curr[idx]:.2f} -> Fixed: {medians[idx]:.2f}"
                )

        filtered_values = np.where(is_outlier, medians, curr)

        self.history[:-1] = self.history[1:]
        self.history[-1] = filtered_values

        return filtered_values.tolist()


class OneEuroFilter:
    """Per-channel 1 Euro Filter: smooths jitter at rest, follows fast motion.

    The cutoff frequency rises with the filtered speed:
    cutoff = min_cutoff + beta * |velocity|. Units follow the input
    (here rad and rad/s).
    """

    def __init__(self, min_cutoff=5.0, beta=5.0, d_cutoff=5.0):
        """Initialize the filter parameters and empty state."""
        if min_cutoff <= 0.0 or d_cutoff <= 0.0:
            raise ValueError("min_cutoff and d_cutoff must be positive")
        if beta < 0.0:
            raise ValueError("beta must not be negative")
        self.min_cutoff = min_cutoff
        self.beta = beta
        self.d_cutoff = d_cutoff
        self.reset()

    def reset(self):
        """Forget the state; the next sample passes through unfiltered."""
        self.x_prev = None
        self.dx_prev = None
        self.t_prev = None

    @staticmethod
    def _alpha(dt, cutoff):
        tau = 1.0 / (2.0 * np.pi * cutoff)
        return 1.0 / (1.0 + tau / dt)

    def process(self, t: float, values: ArrayLike) -> np.ndarray:
        """Filter one multi-channel sample taken at monotonic time t (seconds)."""
        x = np.asarray(values, dtype=np.float64)

        if self.t_prev is None:
            self.x_prev = x.copy()
            self.dx_prev = np.zeros_like(x)
            self.t_prev = t
            return x

        dt = t - self.t_prev
        if dt <= 0.0:
            return self.x_prev.copy()

        dx = (x - self.x_prev) / dt
        alpha_d = self._alpha(dt, self.d_cutoff)
        dx_hat = alpha_d * dx + (1.0 - alpha_d) * self.dx_prev

        cutoff = self.min_cutoff + self.beta * np.abs(dx_hat)
        alpha = self._alpha(dt, cutoff)
        x_hat = alpha * x + (1.0 - alpha) * self.x_prev

        self.x_prev = x_hat
        self.dx_prev = dx_hat
        self.t_prev = t
        return x_hat.copy()


class DeviceClock:
    """Sample time in seconds from the device "timestamp" field.

    The firmware stamps each sample with micros() when it is acquired. This
    gives the real interval between samples, even when the device drops a
    sample before sending it, and does not depend on the nominal rate. It also
    avoids the jitter of the host side: frames arrive in USB batches through a
    2-deep queue polled by the dora timer.
    """

    def __init__(self):
        """Initialize the clock; the first sample is at time 0."""
        self.us_prev = None
        self.t = 0.0

    def update(self, timestamp_us: int) -> tuple[float, bool]:
        """Return the sample time of timestamp_us and whether the device restarted."""
        if self.us_prev is None:
            self.us_prev = timestamp_us
            return self.t, False

        gap = (timestamp_us - self.us_prev) & 0xFFFFFFFF
        self.us_prev = timestamp_us
        # micros() wraps every ~71.6 min, which the mask handles. A huge gap is
        # the timestamp going backwards (device restart): keep the time and let
        # the caller reset the filter.
        if gap >= 1 << 31:
            return self.t, True

        self.t += gap * 1e-6
        return self.t, False


# ==============================================================================
# Core Processor
# ==============================================================================
class KerPoseProcessor:
    """Processes raw angles and applies filters without modifying the physical scale."""

    def __init__(
        self,
        use_hampel: bool = False,
        one_euro: OneEuroFilter | None = None,
    ):
        """Initialize the pose processor with optional Hampel and 1 Euro filters."""
        self.hampel = (
            OnlineHampelFilter(window_size=5, n_sigmas=3.0, min_threshold=5.0)
            if use_hampel
            else None
        )
        self.one_euro = one_euro

    def process(
        self, raw_angles: list[float], t: float | None = None
    ) -> tuple[list[float], list[float]]:
        """Filter raw encoder degrees and transform them into left/right radian lists."""
        filtered = self.hampel.process(raw_angles) if self.hampel else raw_angles

        grip_r_deg = map_range(filtered[7], 0.0, -60.0, -60.0, 10.0)
        grip_l_deg = map_range(filtered[15], 0.0, 60.0, 60.0, -10.0)

        pos_right = np.deg2rad(filtered[:7]).tolist()
        pos_right.append(np.deg2rad(grip_r_deg))

        pos_left = np.deg2rad(filtered[8:15]).tolist()
        pos_left.append(np.deg2rad(grip_l_deg))

        if self.one_euro is not None:
            t = time.perf_counter() if t is None else t
            # Arm joints only: grippers stay raw for grasp timing, so they lead
            # the arm by the filter lag (about 1 / (2 * pi * cutoff)).
            smoothed = self.one_euro.process(t, pos_right[:7] + pos_left[:7]).tolist()
            pos_right = smoothed[:7] + pos_right[7:]
            pos_left = smoothed[7:] + pos_left[7:]

        return pos_right, pos_left


# ==============================================================================
# Encoder & Stream Health
# ==============================================================================
# Channel order of "angles" and "error_mask". The encoders answer in a chain in
# this order (ch1 -> ch16), each one after the previous one, so an encoder that
# stops answering also silences every encoder after it.
CHANNEL_NAMES = [
    *(f"right_joint{i}" for i in range(1, 8)),
    "right_gripper",
    *(f"left_joint{i}" for i in range(1, 8)),
    "left_gripper",
]


def error_mask_of(data: dict) -> int | None:
    """Return the per-channel encoder error flags as a 16-bit mask.

    Firmware 2.1.0 and later send "error_mask" (bit i is channel i + 1).
    Firmware 2.0.0 sends "errors", a list of booleans. Returns None if the
    frame has neither.
    """
    mask = data.get("error_mask")
    if mask is not None:
        return int(mask) & 0xFFFF
    errors = data.get("errors")
    if errors is None:
        return None
    mask = 0
    for i, error in enumerate(errors[: len(CHANNEL_NAMES)]):
        if error:
            mask |= 1 << i
    return mask


def _channels(mask: int) -> list[int]:
    return [i for i in range(len(CHANNEL_NAMES)) if mask >> i & 1]


def _describe(channels: list[int]) -> str:
    return ", ".join(f"{CHANNEL_NAMES[i]} (ch{i + 1})" for i in channels)


class EncoderErrorMonitor:
    """Report changes of the encoder error mask without flooding the log."""

    def __init__(self):
        """Start with no channel in error."""
        self.mask = 0
        self.since = {}

    def update(self, mask: int, now: float) -> list[str]:
        """Take the mask of one frame at host time now (seconds).

        Returns the messages to print: one when channels go into error and one
        when channels recover. Nothing while the mask stays the same.
        """
        messages = []
        added = mask & ~self.mask
        cleared = self.mask & ~mask

        if cleared:
            back = ", ".join(
                f"{CHANNEL_NAMES[i]} (ch{i + 1}) after {now - self.since.pop(i):.2f}s"
                for i in _channels(cleared)
            )
            messages.append(f"[KER Encoder] Answering again: {back}")

        if added:
            for i in _channels(added):
                self.since[i] = now
            first = _channels(mask)[0]
            messages.append(
                f"[KER Encoder] No answer from: {_describe(_channels(added))}. "
                "Their values are not live readings. Check the cables "
                f"up to ch{first + 1}: the encoders answer in a chain from ch1 "
                "to ch16, so one that stops answering silences the ones after it."
            )

        self.mask = mask
        return messages


# How long without a frame before the stream is reported as stopped. The device
# streams at about 1 kHz, so this is far above normal USB batching.
STREAM_TIMEOUT_S = 0.2


class StreamWatchdog:
    """Report when KER stops sending frames and when it starts again.

    The firmware stops streaming by itself when it detects a jump, including a
    joint that was moved while its encoder was not answering. The node then
    receives nothing and the follower keeps its last pose, so say so.
    Call idle() only while the USB link is up: KERStream reports a lost link
    itself.
    """

    def __init__(self, timeout: float = STREAM_TIMEOUT_S):
        """Initialize the watchdog with the timeout in seconds."""
        self.timeout = timeout
        self.last_frame = None
        self.stalled_since = None

    def frame(self, now: float) -> str | None:
        """Record a frame received at host time now (seconds)."""
        message = None
        if self.stalled_since is not None:
            message = (
                "[KER Stream] Frames are arriving again after "
                f"{now - self.stalled_since:.1f}s"
            )
            self.stalled_since = None
        self.last_frame = now
        return message

    def idle(self, now: float) -> str | None:
        """Record that no frame was available at host time now (seconds)."""
        if self.last_frame is None or self.stalled_since is not None:
            return None
        if now - self.last_frame < self.timeout:
            return None
        self.stalled_since = self.last_frame
        return (
            f"[KER Stream] No frame for {now - self.last_frame:.1f}s. The follower holds "
            "its last pose. Check the KER screen: if it shows JUMP STOP or "
            "RECONNECT STOP, fix the cause and press START on the device."
        )


# ==============================================================================
# Main Node App
# ==============================================================================
ONE_EURO_DEFAULTS = {"min_cutoff": 5.0, "beta": 5.0, "d_cutoff": 5.0}


def positive_float(value: str) -> float:
    """Parse a float that must be > 0."""
    x = float(value)
    if x <= 0.0:
        raise argparse.ArgumentTypeError(f"must be positive: {value}")
    return x


def non_negative_float(value: str) -> float:
    """Parse a float that must be >= 0."""
    x = float(value)
    if x < 0.0:
        raise argparse.ArgumentTypeError(f"must not be negative: {value}")
    return x


def main():
    """Act OpenArm KER as a leader of OpenArm."""
    parser = argparse.ArgumentParser()
    parser.add_argument("--hampel", action="store_true", help="Enable Hampel filter")
    parser.add_argument(
        "--one-euro", action="store_true", help="Enable 1 Euro filter on joints"
    )
    parser.add_argument(
        "--min-cutoff",
        type=positive_float,
        help="1 Euro cutoff in Hz at rest; higher = less lag, more jitter "
        f"(default: {ONE_EURO_DEFAULTS['min_cutoff']}).",
    )
    parser.add_argument(
        "--beta",
        type=non_negative_float,
        help="1 Euro cutoff increase in Hz per rad/s; higher = less lag "
        f"when moving (default: {ONE_EURO_DEFAULTS['beta']}).",
    )
    parser.add_argument(
        "--d-cutoff",
        type=positive_float,
        help="1 Euro cutoff in Hz for the velocity estimate "
        f"(default: {ONE_EURO_DEFAULTS['d_cutoff']}).",
    )
    args = parser.parse_args()

    one_euro_args = {
        key: getattr(args, key)
        for key in ONE_EURO_DEFAULTS
        if getattr(args, key) is not None
    }
    if one_euro_args and not args.one_euro:
        print(
            "[Warning] 1 Euro filter options are ignored without --one-euro: "
            + ", ".join(one_euro_args)
        )

    print("Connecting to KER device...")
    stream = KERStream()
    stream.connect()
    stream.send_command(CMD_STREAM)

    print("\n=== Verified Device Metadata ===")
    print(f" Hardware : {stream.metadata.get('hw')}")
    print(f" Firmware : {stream.metadata.get('fw')}")
    print(f" Updated  : {stream.metadata.get('updated')}")
    print("================================\n")

    print("Initializing dora-rs node...")
    node = dora.Node()
    one_euro = (
        OneEuroFilter(**{**ONE_EURO_DEFAULTS, **one_euro_args})
        if args.one_euro
        else None
    )
    clock = DeviceClock()
    processor = KerPoseProcessor(use_hampel=args.hampel, one_euro=one_euro)
    encoder_monitor = EncoderErrorMonitor()
    watchdog = StreamWatchdog()

    print("KER Leader Node Running successfully.\n")
    ### send metadata
    node.send_output(
        "metadata",
        pa.array([json.dumps(stream.metadata)]),
        {"timestamp": time.time_ns()},
    )
    try:
        for event in node:
            if event["type"] == "ERROR":
                print(f"Dora error occurred: {event['error']}")
                break

            elif event["type"] == "STOP":
                print("Received STOP event from dora. Shutting down...")
                break

            if event["type"] != "INPUT":
                continue

            data = stream.recv()
            now = time.monotonic()
            if data is None:
                # While the USB link is down, KERStream reports it and
                # reconnects by itself; the watchdog's hint would point at the
                # wrong cause.
                if stream.is_link_up():
                    message = watchdog.idle(now)
                    if message:
                        print(message)
                continue

            message = watchdog.frame(now)
            if message:
                print(message)

            error_mask = error_mask_of(data)
            if error_mask is not None:
                for message in encoder_monitor.update(error_mask, now):
                    print(message)

            t = None
            if one_euro is not None and "timestamp" in data:
                t, restarted = clock.update(data["timestamp"])
                if restarted:
                    print("[KER Filter] Device timestamp restarted, resetting 1 Euro")
                    one_euro.reset()

            pos_right, pos_left = processor.process(data["angles"], t=t)

            ts = {"timestamp": time.time_ns()}

            node.send_output(
                "follower_position_right",
                build_qpos_output(np.array(pos_right, dtype=np.float32)),
                ts,
            )
            node.send_output(
                "follower_position_left",
                build_qpos_output(np.array(pos_left, dtype=np.float32)),
                ts,
            )
            if error_mask is not None:
                node.send_output(
                    "error_mask", pa.array([error_mask], type=pa.uint16()), ts
                )

            # enc_val = data["encoder_value"]
            # enc_btn = data["encoder_button"]
            #
            # node.send_output("encoder_value", pa.array([enc_val], type=pa.int32()), ts)
            # node.send_output(
            #     "encoder_button", pa.array([int(enc_btn)], type=pa.int32()), ts
            # )
            #
    except KeyboardInterrupt:
        pass

    finally:
        try:
            print("\nShutting down: Sending STANDBY command...")
            stream.send_command(CMD_STANDBY)
            time.sleep(0.1)
        except Exception:
            pass
        stream.close()
        print("KER Leader Node Disconnected safely.")


if __name__ == "__main__":
    main()
