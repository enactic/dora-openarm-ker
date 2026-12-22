# dora-openarm-ker

A [dora-rs](https://dora-rs.ai/) node for leader OpenArm KER (Kinematic Equivalent Replica).

This node reads joint angles from OpenArm KER via USB and outputs them as target positions for follower OpenArm arms.

---

## Quick Start

### 1. Install system dependencies

```bash
sudo apt install libusb-1.0-0-dev
```

### 2. Set up udev rules (run once)

```bash
echo 'SUBSYSTEM=="usb", ATTRS{idVendor}=="303a", MODE="0666"' | sudo tee /etc/udev/rules.d/99-m5stack.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
```

### 3. Connect M5Stack and verify

Plug the M5Stack CoreS3 into your PC via USB and verify the device is recognized:

```bash
lsusb | grep 303a
# 303a:4002 should appear
```

### 4. Use in a dataflow

Add this node to your dataflow YAML. This node reads a received packet from KER whenever it receives an input, so connect a timer to `tick`. Its outputs can be used as inputs of follower [dora-openarm](https://github.com/enactic/dora-openarm) nodes:

```yaml
nodes:
  - id: leader
    build: pip install dora-openarm-ker
    path: dora-openarm-ker
    # args: --hampel --one-euro
    inputs:
      # 250Hz
      tick: dora/timer/millis/4
    outputs:
      - follower_position_left
      - follower_position_right
      - error_mask
      - metadata

  - id: follower-right
    build: pip install dora-openarm
    path: dora-openarm
    args: "--side right --start-on-startup"
    inputs:
      request_state: leader/follower_position_right
      move_position: leader/follower_position_right
    outputs:
      - state
      - status

  - id: follower-left
    build: pip install dora-openarm
    path: dora-openarm
    args: "--side left --start-on-startup"
    inputs:
      request_state: leader/follower_position_left
      move_position: leader/follower_position_left
    outputs:
      - state
      - status
```

Then build and run your dataflow:

```bash
dora build dataflow.yaml --uv
dora run dataflow.yaml --uv
```

See [`dataflow-ker.yaml` in dora-openarm-data-collection](https://github.com/enactic/dora-openarm-data-collection/blob/main/dataflow-ker.yaml) for a complete data collection example with cameras and a recorder.

---

## Options

| Option               | Description                                                                                                                  |
| -------------------- | ---------------------------------------------------------------------------------------------------------------------------- |
| `--hampel`           | Enable a Hampel filter that suppresses spikes in encoder values.                                                             |
| `--one-euro`         | Enable a [1 Euro filter](https://gery.casiez.net/1euro/) that smooths arm joint jitter. Grippers are not filtered.           |
| `--min-cutoff <Hz>`  | 1 Euro cutoff at rest. Higher means less lag and more jitter. Default: `5.0`.                                                |
| `--beta <Hz/(rad/s)>`| How much the cutoff rises with joint speed. Higher means less lag while moving. Default: `5.0`.                              |
| `--d-cutoff <Hz>`    | 1 Euro cutoff for the velocity estimate. Default: `5.0`.                                                                     |

The 1 Euro options take effect only with `--one-euro`. The Hampel filter runs first, so spikes are removed before smoothing.

The 1 Euro filter delays arm joints by roughly `1 / (2π · cutoff)`: about 30 ms at rest with the defaults, about 10 ms at 2 rad/s. Grippers are not delayed, so in recorded data they lead the arm by that amount.

To tune, start with `--beta 0` and lower `--min-cutoff` until jitter at rest is gone, then raise `--beta` until fast motion no longer lags.

## Inputs

| ID                | Description                                                                                                                                  |
| ----------------- | -------------------------------------------------------------------------------------------------------------------------------------------- |
| any (e.g. `tick`) | Each input triggers reading a received packet from KER. Its value is ignored. If no new packet has been received, nothing is output. |

## Outputs

| ID                        | Type                                    | Description                                                                                       |
| ------------------------- | --------------------------------------- | ------------------------------------------------------------------------------------------------- |
| `metadata`                | `string` (JSON)                         | KER device metadata such as `hw`, `fw` and `updated`. Sent only once on startup.                  |
| `follower_position_right` | `struct<qpos: list<float32>>`           | Target positions for the right follower arm: 7 joints and 1 gripper (8 values) in radians.       |
| `follower_position_left`  | `struct<qpos: list<float32>>`           | Target positions for the left follower arm: 7 joints and 1 gripper (8 values) in radians.        |
| `error_mask`              | `uint16`                                | Encoder error flags, sent with each pair of follower positions. See below.                        |

Each output has a `timestamp` metadata in nanoseconds. `follower_position_*` and `error_mask` sent for the same packet share the same `timestamp`.

### Encoder errors

Bit `i` of `error_mask` is set when the encoder of channel `i + 1` is not answering. The value of that joint in `follower_position_*` is not a live reading. Firmware that includes [enactic/openarm_ker_firmware#10](https://github.com/enactic/openarm_ker_firmware/pull/10) holds the joint at the last angle it sent.

| Bits   | Channels                                         |
| ------ | ------------------------------------------------ |
| 0-6    | `right_joint1` - `right_joint7` (ch1 - ch7)      |
| 7      | `right_gripper` (ch8)                            |
| 8-14   | `left_joint1` - `left_joint7` (ch9 - ch15)       |
| 15     | `left_gripper` (ch16)                            |

The encoders answer in a chain from ch1 to ch16, so one that stops answering (for example, because of a loose cable) also silences the ones after it. The bad cable is at the first channel in error or before it. The node prints a warning with the channel names when channels go into error and when they answer again.

Firmware 2.0.0 sends a list of booleans instead of a mask. The node converts it, so `error_mask` has the same format. An encoder that stops answering is reported only by firmware that includes [enactic/openarm_ker_firmware#10](https://github.com/enactic/openarm_ker_firmware/pull/10).

### Stream stops

The firmware stops streaming when it detects a jump of a joint, for example when a joint was moved while its encoder was not answering. The node then outputs nothing and the follower keeps its last pose. When no packet arrives for 0.2 s while the USB link is up, the node prints a warning. A lost USB link is reported by openarm-ker instead. Fix the cause shown on the KER screen and press START on the device. The node continues when packets arrive again.

---

## Development

See [dev/README.md](dev/README.md).

## License

Licensed under the Apache License 2.0. See [LICENSE](LICENSE) for details.

Copyright 2026 Enactic, Inc.

## Code of Conduct

All participation in the OpenArm project is governed by our [Code of Conduct](CODE_OF_CONDUCT.md).
