"""Clickable types: a protocol's signature in the docs links each type to its page, and the ServoDriver protocol sits at
the top of the README and the docs home, so its calls and robot_msgs types are seen at a glance (Zach, 2026-12-11).

Acceptance rulers, written red before the code they judge. The build test runs only where the docs group is installed
(`uv run --group docs pytest tests/test_docs_clickable_types.py`)."""

from __future__ import annotations

import importlib
import inspect
import re
import subprocess
import sys
import textwrap
from pathlib import Path

import pytest
import yaml

from robot_drivers import CONTRACTS, servo

ROOT = Path(__file__).resolve().parents[1]
MESSAGES_PAGE = ROOT / "docs" / "reference" / "messages.md"


class _AnyTagLoader(yaml.SafeLoader):
    """mkdocs.yml carries `!!python/name:` tags; read them as plain strings."""


_AnyTagLoader.add_multi_constructor("", lambda loader, suffix, node: None)


def _python_options() -> dict:
    config = yaml.load((ROOT / "mkdocs.yml").read_text(encoding="utf-8"), Loader=_AnyTagLoader)
    for plugin in config["plugins"]:
        if isinstance(plugin, dict) and "mkdocstrings" in plugin:
            return plugin["mkdocstrings"]["handlers"]["python"]
    raise AssertionError("mkdocs.yml has no mkdocstrings plugin")


def test_signatures_cross_reference_their_types():
    handler = _python_options()
    options = handler["options"]
    assert options.get("signature_crossrefs") is True
    assert options.get("show_signature_annotations") is True
    assert options.get("separate_signature") is True  # WHY: mkdocstrings-python links signatures only when separate


def _section(text: str, marker: str) -> str:
    return text.split(f"[start:{marker}]")[1].split(f"[end:{marker}]")[0]


def test_the_readme_opens_with_the_servo_driver_protocol_as_written_in_servo_py():
    source = inspect.getsource(servo)
    protocol = textwrap.dedent(_section(source, "protocol").split("\n", 1)[1].rsplit("\n", 1)[0]).strip()
    readme = (ROOT / "README.md").read_text(encoding="utf-8")
    shown = re.search(r"```python\n(.*?)```", _section(readme, "protocol"), re.S)
    assert shown, "the README shows the ServoDriver protocol"
    assert readme.index("[start:protocol]") < readme.index("## Quick start"), "at the top, before the quick start"
    assert shown.group(1).strip() == protocol
    assert "class ServoDriver" in protocol and "def read(self) -> ServoState" in protocol


def test_the_docs_home_renders_the_servo_driver_protocol():
    home = (ROOT / "docs" / "index.md").read_text(encoding="utf-8")
    assert "::: robot_drivers.ServoDriver" in home


def _robot_msgs_types() -> set[type]:
    found = set()
    for description in CONTRACTS.values():
        for each in (description.read_type, description.settings_type, description.command_type):
            if each is not None and each.__module__.startswith("robot_msgs."):
                found.add(each)
    return found


def test_every_robot_msgs_type_a_driver_type_names_has_a_page():
    entries = re.findall(r"^::: (robot_msgs\.[\w.]+)$", MESSAGES_PAGE.read_text(encoding="utf-8"), re.M)
    documented = set()
    for path in entries:
        module, name = path.rsplit(".", 1)
        documented.add(getattr(importlib.import_module(module), name))
    missing = sorted(t.__name__ for t in _robot_msgs_types() - documented)
    assert not missing, f"docs/reference/messages.md lacks a `::: robot_msgs...` entry for {missing}"


def test_the_built_servo_driver_signature_links_its_types(tmp_path):
    pytest.importorskip("mkdocs")
    pytest.importorskip("mkdocstrings_handlers.python")
    site = tmp_path / "site"
    done = subprocess.run([sys.executable, "-m", "mkdocs", "build", "--strict", "-d", str(site)], cwd=ROOT,
                          capture_output=True, text=True, stdin=subprocess.DEVNULL, check=False, timeout=900)
    assert done.returncode == 0, done.stderr[-3000:]
    home = (site / "index.html").read_text(encoding="utf-8")
    for name in ("ServoState", "ServoCommand", "UtilityResult"):
        assert re.search(rf'<a [^>]*href="[^"]*#robot_[a-z_.]*{name}"[^>]*>(<[^>]+>)*{name}<', home), (
            f"{name} in the ServoDriver signature on the docs home is not a link")
