# Damiao Wizard

A Dynamixel-Wizard-equivalent desktop GUI for Damiao motors, built on this
repo's SocketCAN-patched DM_CAN SDK. Scan/add motors, view and edit the
register table, switch control modes, enable/disable, live-command a motor
(MIT/Position-Velocity/Velocity), and watch position/velocity/torque
telemetry update in real time.

It only ever talks to the SDK through `DM_CAN.py`'s public API, never to a
transport directly -- swapping `SocketCANTransport` for `SerialDongleTransport`
(see `../transport.py`) needs no changes here.

## Running

From the `damiao-sdk` project root:

```
uv run wizard/main.py
```

On NixOS, PySide6's binary wheel expects standard FHS library paths
(glibc/glib/etc.) that don't exist there by default, so wrap it in
`steam-run` (already handles this exact problem for Steam games, works
fine for any unpatched Linux binary):

```
steam-run uv run wizard/main.py
```

## Notes

- Enable/disable are confirmed against the motor's actual `err` feedback,
  not fire-and-forget.
- The "Engaged" checkbox on the Control tab resends the current command at
  the configured interval (default 1.2s) rather than every tick -- that
  default matches the known-flaky Microchip CAN BUS Analyzer dongle's
  firmware bug (see repo history); lower it once on better CAN hardware.
- The EMERGENCY STOP button disables every tracked motor immediately,
  regardless of which one is selected.
- Register writes take effect immediately but are not persisted across a
  power cycle unless you hit "Save to flash" (which disables the motor
  first, per the SDK).

## What I could verify vs. what still needs a human

I don't have a display in this environment, so I verified the app
compiles and initializes cleanly under Qt's offscreen platform (no crash,
event loop runs) -- that rules out import/syntax errors and gross logic
bugs in widget construction, but **not** actual visual layout, click
behavior, or real motor interaction. Please run it for real (ideally with
a motor connected) and tell me what's broken or awkward.
