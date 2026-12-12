# driver_type and utility

How a protocol becomes a driver type: `@driver_type` derives the robot_models `Contract` from the protocol body and
stores it as `__contract__`; `@utility` marks a protocol method as a standard utility. Why: [the protocol and its
description](../explanation/protocol-and-description.md).

::: robot_drivers.driver_type
