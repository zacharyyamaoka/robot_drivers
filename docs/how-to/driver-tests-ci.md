# Run DriverTests in your driver's CI

**Goal:** every push to a `driver_<maker>` repo runs the same rulers robot_drivers judges every driver by: the type's
conformance suite on your twin, the twin on robot_models' standard model, the recorded-session replay, the D1 message
round trip and the D3 protocol check. One test class does it.

```mermaid
flowchart LR
  file[tests/test_driver.py: protocol, twin, optional fields] --> tests[DriverTests]
  tests --> d2[D2 conformance on the twin]
  tests --> inner[twin runs on the standard model]
  tests --> replay[recorded-session replay]
  tests --> d1[D1 message round trip]
  tests --> d3[D3 protocol check]
  d2 & inner & replay & d1 & d3 --> ci([pytest verdict on every push])
```

## 1. One test file

`tests/test_driver.py` in the driver repo. Set `protocol` and `twin`; add the fields your driver has (the full list is
in [`robot_drivers.testing`](../reference/testing.md)). Here the twin is robot_drivers' own `GenericFOCDriver` over
the standard rigid joint, standing in for yours:

```python
from robot_drivers import GenericFOCDriver, ServoDriver
from robot_drivers.generic_spec import rigid_hinge
from robot_drivers.testing import DriverTests


class TestMyServo(DriverTests):
    protocol = ServoDriver
    twin = lambda: GenericFOCDriver("hinge", model=rigid_hinge())  # your firmware twin, on the standard model
    inner = rigid_hinge  # the standard robot_models model the twin pushes on (JOINT_MODEL)
```

| field | what it buys |
|---|---|
| `protocol`, `twin` (required) | the conformance suite on the twin (D2), the D3 protocol check |
| `inner` | the twin-runs-on-the-standard-model rule and the inner model's own suite; leaving it out is a **fail**, not a skip: every twin runs on robot_models' model of its type |
| `replay_bundle` | recorded real sessions replayed on the twin, every accept, reject and clamp identical (D2) |
| `messages` | a `ladder.MessageCodec`: robot_msgs to the vendor's types and back, lossless (D1) |
| `real` | the real backend's factory, listed for your own gated tests; the rulers never run it |

## 2. Run it

```bash
uv run --group dev pytest -q tests/test_driver.py -rs
```

A real run of the file above (2026-12-11), the skips naming what is not declared yet:

```text
......s...s.....sss......s........ss..s.sss.                             [100%]
SKIPPED [1] driver_rulers.py:59: n/a: only a camera has camera_info()
SKIPPED [1] driver_rulers.py:59: n/a: every setting is supported and the case names no refused value
SKIPPED [1] driver_rulers.py:59: n/a: only an encoder has a zero offset
SKIPPED [1] driver_rulers.py:63: TestMyServo: no replay bundle declared yet
SKIPPED [1] driver_rulers.py:73: TestMyServo: no recorded session to doctor and no doctored_replay given
SKIPPED [1] driver_rulers.py:84: n/a: only a camera has camera_info()
SKIPPED [1] driver_rulers.py:84: n/a: joint_model has no harmless way to show itself: no identify (RobotDx's rule)
SKIPPED [1] driver_rulers.py:84: n/a: only an encoder has a zero offset
SKIPPED [1] driver_rulers.py:115: D0 (the maker's SDK alone, no wrapping) needs the device: opt in with ROBOT_DRIVERS_HARDWARE=1
SKIPPED [3] driver_rulers.py:166: TestMyServo: no D1 codec declared yet (DriverSpec.messages, a ladder.MessageCodec)
32 passed, 12 skipped in 0.99s
```

(Paths shortened; the D0 reason's parenthesis cut.) Leave out `inner` and the same run goes red, which is
the point:

```text
E       AssertionError: TestMyServo: declare DriverSpec.inner, the joint_model part the twin pushes on (the standard robot_models model of a servo)
1 failed, 16 passed, 27 skipped in 0.81s
```

## 3. In GitHub Actions

`.github/workflows/tests.yml` in the driver repo. robot_drivers and its stack are public, so CI installs them from git:

```yaml
name: tests
on: [push, pull_request]
jobs:
  driver-tests:
    runs-on: ubuntu-24.04
    steps:
      - uses: actions/checkout@v4
      - uses: astral-sh/setup-uv@v6
        with:
          python-version: "3.13"
      - name: Install
        run: |
          uv venv .ci-venv
          uv pip install --python .ci-venv --no-sources --group dev . \
            "robot-msgs @ git+https://github.com/zacharyyamaoka/robot_msgs@main" \
            "robot-models-lib @ git+https://github.com/zacharyyamaoka/robot_models@main" \
            "robot-drivers @ git+https://github.com/zacharyyamaoka/robot_drivers@main"
      - name: Driver rulers
        run: .ci-venv/bin/python -m pytest -q tests -rs
```

`--no-sources` ignores the local `[tool.uv.sources]` paths a workstation checkout uses (`/home/bam/...`); robot_drivers'
own `docs.yml` installs the same way. The D0 rung (the vendor SDK on the real device) stays skipped in CI: it runs on
the bench with `ROBOT_DRIVERS_HARDWARE=1`, and `robot-drivers status --run` records it in the
[registry](../registry/index.md).

## 4. Declare it for the registry

`robot-driver.toml` at the driver repo's root names the test class, so the registry runs exactly these rulers:

```toml
schema = "robot-driver/1"

[[driver]]
name = "driver_my_servo"
part_types = ["servo"]
rulers = "tests/test_driver.py::TestMyServo"
backend = "twin"
```

Then [add its devices](add-a-device.md) and pass `robot-drivers check`.
