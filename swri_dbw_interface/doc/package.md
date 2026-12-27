# swri_dbw_interface

This package provides documentation and shared string constants defining common
interface conventions between a drive-by-wire (DBW) system and the SwRI autonomy
stack.

Its practical purpose is to specify a standardized ROS 2 interface between the
autonomy software and a vehicle's native DBW system. A vehicle-specific
translation layer converts between these standardized messages and the native
DBW interface, keeping the autonomy software decoupled from vehicle-specific
implementations.

## Contents

- [Overview](#overview)
- [Conventions](#conventions)
- [Namespace](#namespace)
- [Status Feedback](#status-feedback)
- [Steering Interface](#steering-interface)
- [Throttle Interface](#throttle-interface)
- [Brake Interface](#brake-interface)
- [Speed Interface](#speed-interface)
- [Robotic Mode Interface](#robotic-mode-interface)
- [Transmission Interface](#transmission-interface)
- [Ignition/Engine Interface](#ignitionengine-interface)
- [Turn Signal Interface](#turn-signal-interface)
- [E-Stop Interface](#e-stop-interface)
- [Button Interfaces](#button-interfaces)

## Overview

`swri_dbw_interface` defines an abstract interface to a native vehicle
drive-by-wire system. In practice, this is typically implemented as a
translation layer that wraps the native interface and converts between
`swri_dbw_interface` messages and native DBW messages. This layer may range from
simple message translation to closed-loop controllers, and may consist of one
node or many nodes. What matters is presenting a consistent interface to the
autonomy system, not how the translation layer is structured internally.

This interface was designed for actuated gas/brake Ackermann-steered vehicles
(as opposed to tracked vehicles or vehicles that provide intrinsic speed
control), and can be extended as other vehicle types are encountered.

Because drive-by-wire capabilities vary across platforms, adaptations may be
needed for specific circumstances. Any deviations should be documented alongside
the vehicle-specific implementation.

When new features are needed, develop them according to the conventions below,
test and refine them on a real use case, and merge them into this specification
once they are generic and mature.

## Conventions

The following conventions keep DBW implementations consistent across platforms:

1. Every axis of control should have a command topic, used by the autonomy stack
   to control the hardware, and a feedback topic, used to report the current
   state of the axis (or the predicted state if no hardware feedback is
   available).

2. Command topic names should end with `_command`.

3. Feedback topic names should end with `_feedback`.

4. Other topics should be named so it is obvious whether they are inputs to or
   outputs from the DBW system.

5. Prefer strings (with shared constants) over integer enumerations so topics
   are easy to inspect with `ros2 topic echo`. Shared constants are defined in
   [device_states.hpp](../include/swri_dbw_interface/device_states.hpp).

6. For axes that change infrequently (for example, transmission), publish the
   feedback topic with transient local durability QoS. Publish whenever the
   state changes and at a fixed slow rate (for example, 1 Hz) for easier
   playback with bag files; this rate can be a configurable parameter. This
   specification labels topics following this convention as `SLOW/ONCHANGE`.

7. Prefer topics over services so interactions are recorded in bag files.

8. If a DBW implementation provides feedback for an axis but does not support
   control of it, it is acceptable to either subscribe and ignore messages on
   the command topic or not subscribe to the command topic at all.

9. Use the ROS logging macros (`RCLCPP_*` / node loggers) to provide useful
   diagnostics without spamming the console.

## Namespace

By convention, all topics related to the drive-by-wire system live in the
`/vehicle_interface` namespace.

## Status Feedback

Most axes and devices have a status feedback topic published at `SLOW/ONCHANGE`.
In all cases, the `status` field should follow the convention described in the
`marti_common_msgs/msg/HealthStatus` message definition, and the `message` field
should contain an informative description of the most critical issue.

Some systems provide specific health feedback for critical devices such as
steering, throttle, or brake. Otherwise, status feedback typically reflects
whether the interface node is communicating with the DBW hardware.

## Steering Interface

The steering interface has two main topics for control and one for health:

- `/vehicle_interface/steering_command` (`marti_common_msgs/msg/Float64Stamped`,
  subscription) — Desired position of the steering axis normalized to
  `[0.0, 1.0]`. Expected at a constant rate from the autonomy system (typically
  50 Hz).

- `/vehicle_interface/steering_feedback` (`marti_common_msgs/msg/Float64Stamped`,
  publication) — Measured position of the steering axis normalized to
  `[0.0, 1.0]`. Expected to be published at a constant rate (typically 50 Hz).

The steering axis is typically normalized across the documented range of the
underlying DBW system (for example, `[0, 1023]`). The direction does not matter
(`0.0` may map to full left or full right) and is accounted for during steering
calibration.

Some platforms only use a small portion of their documented range (for example,
a documented range of `[0, 65535]` with useful travel only over `[4000, 8000]`).
In those cases, mapping slightly more than the usable range (for example,
`[3500, 8500]`) works better with steering calibration tools.

Providing steering feedback even in manual mode is very helpful for calibration
and for continuity when switching into robotic mode. Without it, steering must
be calibrated under robotic control with a joystick.

- `/vehicle_interface/steering_status` (`marti_common_msgs/msg/HealthStatus`,
  publication) — Summarized health status of the steering system.
  `SLOW/ONCHANGE`.

## Throttle Interface

The throttle interface has two main topics for control and one for health:

- `/vehicle_interface/throttle_command` (`marti_common_msgs/msg/Float64Stamped`,
  subscription) — Desired position of the throttle axis normalized to
  `[0.0, 1.0]`. Expected at a constant rate from the autonomy system (typically
  50 Hz).

- `/vehicle_interface/throttle_feedback` (`marti_common_msgs/msg/Float64Stamped`,
  publication) — Measured position of the throttle axis normalized to
  `[0.0, 1.0]`. Expected to be published at a constant rate (typically 50 Hz).

The throttle axis is typically normalized across the documented range of the
underlying DBW system (for example, `[0, 1023]`).

- `/vehicle_interface/throttle_status` (`marti_common_msgs/msg/HealthStatus`,
  publication) — Summarized health status of the throttle control system.
  `SLOW/ONCHANGE`.

## Brake Interface

The service brake interface has two main topics for control and one for health:

- `/vehicle_interface/brake_command` (`marti_common_msgs/msg/Float64Stamped`,
  subscription) — Desired position of the brake axis normalized to `[0.0, 1.0]`.
  Expected at a constant rate from the autonomy system (typically 50 Hz).

- `/vehicle_interface/brake_feedback` (`marti_common_msgs/msg/Float64Stamped`,
  publication) — Measured position of the brake axis normalized to `[0.0, 1.0]`.
  Expected to be published at a constant rate (typically 50 Hz).

The brake axis is typically normalized across the documented range of the
underlying DBW system (for example, `[0, 1023]`).

- `/vehicle_interface/brake_status` (`marti_common_msgs/msg/HealthStatus`,
  publication) — Summarized health status of the brake control system.
  `SLOW/ONCHANGE`.

## Speed Interface

On some platforms, throttle and brake control are handled internally by the DBW
system and a speed interface is exposed instead. DBW systems with throttle and
brake interfaces may also provide speed feedback.

- `/vehicle_interface/speed_command` (`marti_common_msgs/msg/Float64Stamped`,
  subscription) — Desired positive speed in m/s. Expected at a constant rate
  from the autonomy system (typically 50 Hz).

- `/vehicle_interface/speed_feedback` (`marti_common_msgs/msg/Float64Stamped`,
  publication) — Measured speed in m/s. Expected to be published at a constant
  rate (typically 50 Hz).

- `/vehicle_interface/speed_status` (`marti_common_msgs/msg/HealthStatus`,
  publication) — Summarized health status of the speed control system.
  `SLOW/ONCHANGE`.

## Robotic Mode Interface

The robotic mode interface controls and monitors whether the DBW system has
control of the vehicle:

- `/vehicle_interface/robotic_mode_command` (`marti_common_msgs/msg/BoolStamped`,
  subscription) — Requests putting the vehicle into (`true`) or out of (`false`)
  robotic mode. Messages may be ignored if preconditions are not met, but
  ignored requests should be logged. Expected only when a change is requested.

- `/vehicle_interface/robotic_mode_feedback` (`marti_common_msgs/msg/BoolStamped`,
  publication) — Reports whether the DBW system currently has control (`true`)
  or the vehicle is under manual control (`false`).

Most platforms only allow robotic mode to be enabled externally by an operator;
for those systems, no subscription to `robotic_mode_command` is added.

- `/vehicle_interface/robotic_mode_status` (`marti_common_msgs/msg/HealthStatus`,
  publication) — Summarized health status of robotic mode control and feedback.
  `SLOW/ONCHANGE`.

## Transmission Interface

The transmission interface has two main topics for control and one for health:

- `/vehicle_interface/transmission_command` (`marti_common_msgs/msg/StringStamped`,
  subscription) — Desired transmission range. If the vehicle is not in a state
  where the transmission can be shifted, the command should be discarded rather
  than queued, and the rejection logged. Expected only when a shift is
  requested. Requests for unknown ranges should be logged and ignored.

- `/vehicle_interface/transmission_feedback` (`marti_common_msgs/msg/StringStamped`,
  publication) — Current state of the transmission. `SLOW/ONCHANGE`.

Common transmission range values are defined as constants in
[swri_dbw_interface/device_states.hpp](../include/swri_dbw_interface/device_states.hpp):

- `TRANSMISSION_PARK` = `"park"`
- `TRANSMISSION_REVERSE` = `"reverse"`
- `TRANSMISSION_DRIVE` = `"drive"`
- `TRANSMISSION_DRIVE_LOW` = `"drive_low"`
- `TRANSMISSION_NEUTRAL` = `"neutral"`
- `TRANSMISSION_SHIFTING` = `"shifting"` *(feedback only)*
- `TRANSMISSION_UNKNOWN` = `"unknown"` *(feedback only)*

Some applications require additional gears (for example, specifically requesting
high or low range for teleoperation). These are not typically requested by
autonomous systems, but implementations should handle unknown values gracefully.

- `/vehicle_interface/transmission_status` (`marti_common_msgs/msg/HealthStatus`,
  publication) — Current health status of the transmission interface.
  `SLOW/ONCHANGE`.

## Ignition/Engine Interface

The ignition/engine interface has two topics for interacting with the engine and
one for health:

- `/vehicle_interface/engine_command` (`marti_common_msgs/msg/BoolStamped`,
  subscription) — Starts (`true`) or stops (`false`) the engine. If the vehicle
  is not in a valid state to start or stop the engine, log a message and discard
  the command. Expected only when a change is requested.

- `/vehicle_interface/engine_feedback` (`marti_common_msgs/msg/BoolStamped`,
  publication) — Current state of the engine (`true` if running, `false` if
  stopped). `SLOW/ONCHANGE`.

- `/vehicle_interface/engine_status` (`marti_common_msgs/msg/HealthStatus`,
  publication) — Current health status of the engine system. `SLOW/ONCHANGE`.

## Turn Signal Interface

The turn signal interface has two topics for managing turn signals and one for
health:

- `/vehicle_interface/turn_signal_command` (`marti_common_msgs/msg/StringStamped`,
  subscription) — Commands the turn signals. A new state is held until a
  subsequent command is received.

- `/vehicle_interface/turn_signal_feedback` (`marti_common_msgs/msg/StringStamped`,
  publication) — Current state of the turn signals. `SLOW/ONCHANGE`.

Common turn signal values are defined as constants in
[swri_dbw_interface/device_states.hpp](../include/swri_dbw_interface/device_states.hpp):

- `TURN_SIGNAL_NONE` = `"none"`
- `TURN_SIGNAL_LEFT` = `"left"`
- `TURN_SIGNAL_RIGHT` = `"right"`
- `TURN_SIGNAL_HAZARD` = `"hazard"`

- `/vehicle_interface/turn_signal_status` (`marti_common_msgs/msg/HealthStatus`,
  publication) — Current health status of the turn signal device.
  `SLOW/ONCHANGE`.

## E-Stop Interface

The e-stop interface asserts an emergency stop (when supported) and reports the
current e-stop condition (when available):

- `/vehicle_interface/estop_command` (`marti_common_msgs/msg/BoolStamped`,
  subscription) — Asserts (`true`) or clears (`false`) an e-stop condition.
  Expected only when a change is requested. The state is held until changed by a
  subsequent message. An e-stop command should not be ignored.

- `/vehicle_interface/estop_feedback` (`marti_common_msgs/msg/BoolStamped`,
  publication) — Current state of the e-stop condition, whether asserted by a
  command or by external hardware.

- `/vehicle_interface/estop_status` (`marti_common_msgs/msg/HealthStatus`,
  publication) — Current health status of the e-stop device interface.
  `SLOW/ONCHANGE`.

## Button Interfaces

Button interfaces report feedback from physical buttons accessible through a DBW
system (such as steering wheel or console buttons):

- `/vehicle_interface/buttons/<NAME>_feedback` (`marti_common_msgs/msg/BoolStamped`,
  publication) — Current state of the button. `SLOW/ONCHANGE`.
