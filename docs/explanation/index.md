# Explanation

Why robot_drivers is shaped the way it is. Start with the three pieces; the rest goes one level deeper on each.

```mermaid
flowchart LR
  protocol["<b>protocol</b><br/>ServoDriver …<br/>the whole contract"] --- generic["<b>stock driver</b><br/>GenericServoDriver …<br/>passes, touches nothing real"]
  generic --- tests["<b>tests</b><br/>check · DriverTests<br/>the D0–D3 ladder"]
  tests --- protocol
```

| page | the question it answers |
|---|---|
| [The three pieces](three-pieces.md) | What is robot_drivers, exactly, and how do protocol, stock driver and tests fit together? |
| [The protocol and its description](protocol-and-description.md) | Why is the contract both a `typing.Protocol` and a `Contract` / `contracts.json`, and who reads which? |
| [Twins and physics](twins.md) | Why does every twin run on robot_models' physics, and what is a twin judged on? |
| [The D-ladder](ladder.md) | What does it mean for a driver to be "done", rung by rung? |
| [Scope](scope.md) | What is in this package, and where does everything else live? |
| [System](system.md) | The chain from a physics model to a component on a robot's ports. |
| [Domain model](domain-model.md) | Every public type and function, drawn from the code. |
| [Contract](contract.md) | What a caller may rely on, and what is refused. |
| [Decisions](../peps/index.md) | The forks taken, each with the option that lost. |
| [Built on · Used by](graph.md) | Where the package sits among the others. |

The key decisions, in one line each:

- [PEP 0001](../peps/0001-robot-drivers-owns-the-outside.md): robot_drivers owns the outside of every part;
  robot_models keeps the inside (the physics).
- [PEP 0004](../peps/0004-every-foc-driver-is-one-type-the-servo.md): every FOC driver is one type, the servo, with
  one model slot inside.
- [PEP 0005](../peps/0005-a-driver-registers-its-devices-as-static-driver.md): a driver claims its devices as static
  data (`robot-driver.toml`), read without importing it.
- [PEP 0008](../peps/0008-the-protocol-is-the-contract-servodriver-style-protocols.md): the protocol is the contract;
  utilities are methods on it; `check()` and `DriverTests` are the test entry.
