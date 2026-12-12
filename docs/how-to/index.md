# How-to guides

One goal each. They assume you have done the [tutorial](../tutorial/index.md); every Python block runs and prints
what it shows.

## Write and test drivers

| guide | goal |
|---|---|
| [Write a driver for a new device](write-a-driver.md) | wrap a vendor SDK as an existing protocol, judge it on a twin |
| [Add a new part type](add-a-part-type.md) | a protocol, a stock driver and a read rule for a part nothing covers yet |
| [Use a custom physics model](custom-physics.md) | run the stock servo over a ladder rung, any joint model, or your own |
| [Run DriverTests in your driver's CI](driver-tests-ci.md) | one test class, every rung, on every push |
| [Adopt the ladder with a DriverSpec](adopt-the-ladder.md) | the older spec-based form of the same rulers |

## Operate drivers

| guide | goal |
|---|---|
| [Run a driver's utilities](run-utilities.md) | check comms, reboot, identify, dry runs |
| [Add a new device, update a driver](add-a-device.md) | register what a driver claims, pass the gate, land |
| [Read the registry](registry-cli.md) | every driver's ladder, from the CLI or the page |
| [Wrap a driver as a component](component.md) | put a driver on like_keras ports (robot_components) |
