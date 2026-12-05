# Changelog

## Unreleased

> **The `.ino` change needs hardware verification before flashing.**

### Fixed
- Cameras delivering a larger resolution than requested were cropped to the top-left instead of scaled.
- After a pivot nudge, the next forward command could leave one wheel at PWM 0.
- Frame staleness used the wall clock, so a clock step could hide a frozen camera.
- The HUD ignored a custom `--config` when drawing its overlay.
- Non-ASCII credentials raised an exception in the HUD request handler.
- Binding the HUD to `::1` failed.
- `R` reset and the startup handshake could be confused by empty or queued serial lines.
- Camera release could race the capture thread.
- The light theme was overridden by dark base styles, leaving unreadable controls.
- The simulator's sweep and presets behaviour around latched faults; the sweep no longer auto-clears a latch.

### Changed
- Config loading rejects unknown keys and wrongly typed values.
- `/?token=...` now redirects (303) to `/` after setting the session cookie.
- Token-less HUD requests must use a local `Host` header.
- `SIGTERM` now shuts down cleanly.
- Firmware rejects lines containing NUL bytes.
- The demo video no longer autoplays.
- Web caching reduced from one year to one hour (file names are not hashed); missing files return 404.

### Added
- Regression, closed-loop firmware, parity, property and simulator tests; CI web job.
- `docs/TRACEABILITY.md`.
