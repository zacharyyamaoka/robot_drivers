"""The standard page of each part type, as data (the vocabulary is `interfaces.page`).

    from robot_drivers import CAMERA_RGBD, COMPUTE, SERVO
    SERVO.page          # State, Command, Settings
    CAMERA_RGBD.page    # Stream, State, Settings
    COMPUTE.page        # Overview, Clock, Filesystems, Settings (the machine itself)
    GPU.page            # one GPU (interfaces.computer_parts): every part of the computer has its own page

Each contract module attaches its page (`SERVO = Contract(..., page=SERVO_PAGE)`); this module holds them side by side so
a viewer author reads every page in one place. Field paths are the contract's message fields (tests check each exists).
WHY no imports of the contracts here: pages are plain data, and the contract modules import them.
"""

from __future__ import annotations

from robot_drivers.page import (
    CommandForm,
    Field,
    Link,
    Page,
    Plot,
    Section,
    SettingsForm,
    Stream,
    Values,
)

# ---------------------------------------------------------------------------------------------------- servo

SERVO_PAGE = Page("Servo", (
    Section("State", (
        Link(title="Joint", field="name", to="joint"),
        Plot(title="Motion", fields=(Field("position", "rad"), Field("velocity", "rad/s"))),
        Plot(title="Effort", fields=(Field("effort", "N.m"),)),
        Plot(title="Health", fields=(Field("temperature", "degC"), Field("voltage", "V"))),
        Values(title="Now", fields=(
            Field("position", "rad"), Field("velocity", "rad/s"), Field("effort", "N.m"), Field("temperature", "degC"),
            Field("voltage", "V"), Field("fault"), Field("seq"), Field("header.stamp", "s", "stamp"),
        )),
    )),
    # WHY generated from the command type (Zach, 2026-12-10: "the Command tab is generated from the contract's command
    # type"): no fields named, so every ServoCommand field gets a control; a part type may add a richer panel beside it.
    Section("Command", (CommandForm(title="Send a command"),)),
    Section("Settings", (SettingsForm(title="Settings"),)),
))

# ---------------------------------------------------------------------------------------------------- cameras

_CAMERA_STATE = Section("Frame", (
    Values(title="Frame", fields=(Field("header.stamp", "s", "stamp"), Field("header.frame_id", "", "frame"))),
))
_CAMERA_SETTINGS = Section("Settings", (SettingsForm(title="Settings"),))


def _camera_page(stream: Section) -> Page:
    # WHY one builder (Zach, 2026-11-29: "all cameras should look the same from the outside"): the three pages differ
    # only in the stream section, as the three contracts differ only in the frame `read()` returns.
    return Page("Camera", (stream, _CAMERA_STATE, _CAMERA_SETTINGS))


CAMERA_RGB_PAGE = _camera_page(Section("Stream", (
    Stream(title="Image", field="", show="image"),
    Values(title="Encoding", fields=(Field("encoding"),)),
)))

CAMERA_RGBD_PAGE = _camera_page(Section("Stream", (
    Stream(title="Colour", field="color", show="image"),
    Stream(title="Depth", field="depth", show="depth"),
    Values(title="Encoding", fields=(Field("color.encoding", "", "colour"), Field("depth.encoding", "", "depth"))),
)))

CAMERA_HYPERSPECTRAL_PAGE = _camera_page(Section("Stream", (
    Stream(title="Cube", field="", show="spectral"),
    Values(title="Bands", fields=(Field("wavelengths", "m"),)),
)))

# ---------------------------------------------------------------------------------------------------- the computer
# WHY one page per part type and no sub-pages (Zach, 2026-12-10: "the computer also has its sub parts, RAM, GPU, etc each
# of these are actually their own Part. with their own page and everything"): which computer holds which GPU is RobotDx's
# connection tree; each page shows one part. The settings are the reader's own (sample period) on every one of them.

_READER = Section("Settings", (SettingsForm(title="Reader settings"),))

COMPUTE_PAGE = Page("Computer", (
    Section("Overview", (
        Values(title="Computer", fields=(
            Field("name", "", "host"), Field("board"), Field("uptime", "s"), Field("load_average", "1", "load average"),
            Field("header.stamp", "s", "stamp"),
        )),
        Plot(title="Load average", fields=(Field("load_average", "1", "1, 5, 15 min"),)),
    )),
    Section("Clock", (
        Plot(title="Offset", fields=(Field("clock.offset", "s", "offset"),)),
        Values(title="Sync", fields=(
            Field("clock.source", "", "source"), Field("clock.synced", "", "synced"), Field("clock.offset", "s", "offset"),
            Field("clock.server", "", "server"),
        )),
    )),
    Section("Filesystems", (
        Plot(title="Used", fields=(Field("filesystem_used", "B", "used"),)),
        Values(title="Now", fields=(
            Field("filesystems", "", "mount point"), Field("filesystem_total", "B", "total"),
            Field("filesystem_used", "B", "used"), Field("filesystem_free", "B", "free"),
        )),
    )),
    # WHY no command section: the computer takes no command.
    _READER,
))

CPU_PAGE = Page("CPU", (
    Section("CPU", (
        Plot(title="Load per core", fields=(Field("load", "%"),)),
        Plot(title="Temperature", fields=(Field("temperature", "degC", "package"),)),
        Plot(title="Frequency per core", fields=(Field("frequency", "Hz"),)),
        Values(title="Now", fields=(
            Field("model"), Field("logical_cores", "", "logical cores"), Field("physical_cores", "", "physical cores"),
            Field("temperature", "degC", "package"), Field("header.stamp", "s", "stamp"),
        )),
    )),
    _READER,
))

MEMORY_PAGE = Page("Memory", (
    Section("Memory", (
        Plot(title="Used", fields=(Field("used", "B"), Field("swap_used", "B", "swap used"))),
        Values(title="Now", fields=(
            Field("total", "B"), Field("used", "B"), Field("available", "B"), Field("swap_total", "B", "swap total"),
            Field("swap_used", "B", "swap used"), Field("header.stamp", "s", "stamp"),
        )),
    )),
    _READER,
))

GPU_PAGE = Page("GPU", (
    Section("GPU", (
        Plot(title="Load", fields=(Field("load", "%"),)),
        Plot(title="Heat and power", fields=(Field("temperature", "degC"), Field("power", "W"))),
        Plot(title="Memory", fields=(Field("memory_used", "B", "used"),)),
        Plot(title="Fans", fields=(Field("fan_duty", "%", "fan duty"),)),
        Values(title="Now", fields=(
            Field("name"), Field("index"), Field("load", "%"), Field("memory_used", "B", "memory used"),
            Field("memory_total", "B", "memory total"), Field("temperature", "degC"), Field("power", "W"),
            Field("power_limit", "W", "power limit"), Field("clock", "Hz"), Field("memory_clock", "Hz", "memory clock"),
            Field("uuid"), Field("bus_id", "", "PCI bus"),
        )),
    )),
    _READER,
))

FAN_PAGE = Page("Fan", (
    Section("Fan", (
        Plot(title="Speed", fields=(Field("rpm", "rpm", "speed"),)),
        Plot(title="Drive", fields=(Field("duty", "%"),)),
        Values(title="Now", fields=(Field("name"), Field("rpm", "rpm", "speed"), Field("duty", "%"), Field("alarm"))),
    )),
    _READER,
))

DISK_PAGE = Page("Disk", (
    Section("Disk", (
        Plot(title="Traffic", fields=(Field("read_rate", "B/s", "read"), Field("write_rate", "B/s", "write"))),
        Plot(title="Temperature", fields=(Field("temperature", "degC"),)),
        Values(title="Now", fields=(
            Field("name", "", "device"), Field("model"), Field("serial"), Field("capacity", "B"),
            Field("temperature", "degC"), Field("mountpoints", "", "mount points"),
        )),
    )),
    _READER,
))

NETWORK_INTERFACE_PAGE = Page("Network interface", (
    Section("Network interface", (
        Plot(title="Traffic", fields=(Field("receive_rate", "B/s", "receive"), Field("send_rate", "B/s", "send"))),
        Values(title="Now", fields=(Field("name"), Field("up"), Field("link_speed", "bit/s", "link speed"))),
    )),
    _READER,
))

# ---------------------------------------------------------------------------------------------------- the CAN bus
# WHY no command section: the bus takes no command (its frames are the servos'); its page is the health of the link
# every board hangs off, so a bus going passive is seen here and not as servos that stopped answering.

CAN_BUS_PAGE = Page("CAN bus", (
    Section("Bus", (
        Values(title="Now", fields=(
            Field("state"), Field("nominal_bitrate", "bit/s", "nominal bitrate"), Field("data_bitrate", "bit/s", "data bitrate"),
            Field("tx_frame_count", "", "frames sent"), Field("rx_frame_count", "", "frames received"),
            Field("tx_error_count", "", "transmit errors (TEC)"), Field("rx_error_count", "", "receive errors (REC)"),
            Field("adapter"), Field("header.stamp", "s", "stamp"),
        )),
        Plot(title="Error counters", fields=(Field("tx_error_count", "1", "transmit (TEC)"),
                                             Field("rx_error_count", "1", "receive (REC)"))),
        Plot(title="Traffic", fields=(Field("tx_frame_count", "1", "frames sent"),
                                      Field("rx_frame_count", "1", "frames received"))),
    )),
    Section("Settings", (SettingsForm(title="Bus settings"),)),
))

# ---------------------------------------------------------------------------------------------------- switch

# WHY one page for every kind (docs/peps/0003): a light, a vacuum and an air valve read and switch the same way.
SWITCH_PAGE = Page("Switch", (
    Section("State", (
        Values(title="Now", fields=(Field("on"), Field("name"), Field("header.stamp", "s", "stamp"))),
    )),
    # WHY generated (as SERVO's): no fields named, so every SwitchCommand field gets a control.
    Section("Command", (CommandForm(title="Switch"),)),
    Section("Settings", (SettingsForm(title="Settings"),)),
))

__all__ = [
    "CAMERA_HYPERSPECTRAL_PAGE", "CAN_BUS_PAGE", "CAMERA_RGBD_PAGE", "CAMERA_RGB_PAGE", "COMPUTE_PAGE", "CPU_PAGE", "DISK_PAGE", "FAN_PAGE",
    "GPU_PAGE", "MEMORY_PAGE", "NETWORK_INTERFACE_PAGE", "SERVO_PAGE", "SWITCH_PAGE",
]
