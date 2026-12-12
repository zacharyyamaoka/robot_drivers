# robot-drivers

<!-- WHY a hero (Zach, 2026-12-10: "a hero video/image/diagram on each home page that really at a glance tells you what
you want to see"). Default: the system diagram. Replace with a short video or image of the real thing when there is
one: <figure class="hero" markdown>![what it shows](assets/hero.png)<figcaption>…</figcaption></figure>
(assets/hero.png is the README's hero: the first gallery example's first figure, refreshed on every docs build). -->
<div class="hero" markdown>

--8<-- "docs/explanation/system.md:diagram"

</div>

--8<-- "README.md:overview"

## The servo driver, at a glance

<!-- WHY rendered, not the README's code block (Zach, 2026-12-11: clickable types): each call's robot_msgs type is a
link to its page (mkdocstrings signature_crossrefs; reference/messages.md). The README shows the same class as code. -->
::: robot_drivers.ServoDriver
    options:
      show_root_heading: false
      show_root_toc_entry: false
      show_source: false
      show_bases: false
      show_if_no_docstring: true
      heading_level: 3

## Quick start

--8<-- "README.md:quickstart"

## Scope

--8<-- "docs/explanation/scope.md:scope"

[More on scope](explanation/scope.md) · [the contract](explanation/contract.md)

## Built on

--8<-- "README.md:built-on"

## Used by

--8<-- "README.md:used-by"

## Where to go next

<!-- WHY here, not in the README (Zach, 2026-12-11: "really slim it down... most of the stuff should be in the
documentation"): the docs map is for someone already on the docs site. -->
| | |
|---|---|
| [Tutorial](tutorial/index.md) | learn it by doing in three steps: drive the generic servo, watch a broken driver fail, write your own |
| [Gallery](gallery/index.md) | runnable examples with pictures: one protocol on three physics, broken drivers going red, every type's scorecard |
| [How-to](how-to/index.md) | one goal each: [write a driver for a new device](how-to/write-a-driver.md), [add a part type](how-to/add-a-part-type.md), [custom physics](how-to/custom-physics.md), [utilities](how-to/run-utilities.md), [DriverTests in CI](how-to/driver-tests-ci.md) |
| [Reference](reference/index.md) | [one page per driver type](reference/types/index.md), each led by its protocol's source; the API, generated from the code |
| [Explanation](explanation/index.md) | why: [the three pieces](explanation/three-pieces.md), [protocol and description](explanation/protocol-and-description.md), [twins and physics](explanation/twins.md), [the ladder](explanation/ladder.md), the [decisions](peps/index.md) |
