# check and Report

`check(protocol, make)` runs a driver type's conformance suite on any driver and returns a `Report`. Underneath it is
`robot_drivers.conformance` (`Case`, `run_case`, every check), which `DriverTests` and the D2 rung run too. What each
check asserts, per type, is in the **Conformance** section of each [driver type page](types/index.md).

::: robot_drivers.report

## The suite

::: robot_drivers.conformance
    options:
      members: [Case, Outcome, NotApplicable, checks, run_case]
