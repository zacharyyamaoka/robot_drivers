# Tutorial

Three steps, about fifteen minutes, no hardware. By the end you have driven the stock servo, watched the suite fail a
broken driver, and written a driver of your own that goes from red to green. Every code block runs, in order, and
prints exactly what is shown (`tests/test_docs_code_runs.py` checks each one on every test run).

```bash
uv run --project /home/bam/robot_drivers python
```

| step | you will | you learn |
|---|---|---|
| [1 · Drive the generic servo](first-servo.md) | make `GenericServoDriver`, read it, command it, configure it, run its utilities, `check` it | the protocol's calls, robot_msgs in and out, a utility's side effect, the suite's verdict |
| [2 · Check a driver](check-a-driver.md) | run the suite on a driver that ignores its commands | how a failure reads, what `Report` holds |
| [3 · Write your own driver](your-own-driver.md) | write a servo driver from nothing on `ActuatorBase`, see two checks fail, fix them | the six methods a driver writes, and what the base does for you |

Then the [gallery](../gallery/index.md), easiest first: the suite on the stock servo, one protocol on three physics
models, broken drivers going red, and every part type's scorecard. Each example runs on every docs build.

After the tutorial: [write a driver for a new device](../how-to/write-a-driver.md), or read
[the three pieces](../explanation/three-pieces.md) for the why.
