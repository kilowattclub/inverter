# Changelog

## Unreleased

### Changed

- Simplify the code and tests. Behaviour and the public API are unchanged.

## [0.4.3] - 2026-09-26

### Fixed

- Reopen disconnected serial adapters by their configured path with bounded
  backoff. Return `Error::Disconnected` immediately so samples and commands
  cannot cross a reconnection; only subsequent reads reopen the port.
- Reject mock overrides without a timeout and clear overrides on passive.
- Preserve surplus solar export during mock house-only discharge.
- Include FoxESS read time in telemetry age.
- Decode signed and unsigned 64-bit registers and reject invalid write scales.
- Validate Modbus write acknowledgements and distinguish TCP transactions.

### Changed

- Shorten the README, API comments and commissioning instructions.

## [0.4.2] - 2026-09-06

### Fixed

- Fix H1 remote-control TTL programming: clear the old setpoint, enable before
  setting TTL, pace writes by 30 ms, and verify TTL read-back before applying
  power. Failures return to passive instead of reporting an unverified timeout.
- Make the existing full-battery mock test deterministic.

### Added

- Command regression tests for the enable-time timeout reset, ignored timeout
  writes and failed power writes.
- Bounded FoxESS commissioning scripts for charge, export and passive commands.

### Changed

- Clarify that FoxESS commands set inverter AC power, while battery losses and
  separate solar generation change battery and grid measurements.

## [0.4.1] - 2026-08-27

### Added

- `open`, `OpenOptions` and `MockOptions` provide fail-closed,
  configuration-driven construction for the mock, relay-backed mock and
  FoxESS serial drivers.

## [0.4.0] - 2026-08-17

### Added

- `Mode::Hold`, `Command::hold` and `InverterExt::hold` keep battery power at
  zero behind the inverter's native one-shot watchdog. FoxESS implements hold
  as zero remote active power; the relay mock displays it with all channels
  off.

### Fixed

- The mock no longer reports battery power that cannot physically flow: an
  empty battery cannot discharge, a full battery cannot charge, and a
  house-only discharge is capped at the household's net demand.

## [0.3.1] - 2026-08-17

### Added

- `MockInverter::with_waveshare_relay` and `RelayMockInverter` optionally
  display passive, charge, house-discharge and grid-export commands on a
  Waveshare Modbus RTU Relay 4CH. Writes are read back, TTL expiry returns the
  indicator to passive, and `close` switches every channel off.

## [0.3.0] - 2026-08-16

### Changed

- Non-passive command constructors and `InverterExt` methods now require an
  explicit `Duration` TTL; the implicit five-minute default and
  `holding_for` override were removed.
- Writable drivers must arm a one-shot timeout in the inverter for every
  non-passive command, replace the previous timeout when applying a new
  command, and cancel it on passive. Drivers that cannot provide those
  guarantees must refuse the override without changing inverter state.
- Process lifecycle cleanup remains the application's responsibility; the
  inverter-side timeout is the fail-safe that survives controller failure.
- The FoxESS H1 driver now applies charge and grid-export commands through the
  inverter's remote-control block. It disables any old command, programs
  self-use as the fallback, writes the command TTL to register 44001, and
  arms the native countdown by writing active power to 44002. Passive disables
  remote control, and house-only discharge is refused because this register
  cannot guarantee that energy will not cross the meter.

### Fixed

- A zero-length inverter timeout is no longer considered dead-controller-safe.

## [0.2.0] - 2026-08-02

### Changed

- The single-value `InverterExt` reads are now spelled `get_*`
  (`get_soc_pct`, `get_battery_kw`, `get_grid_kw`, `get_load_kw`,
  `get_solar_kw`, `get_export_kw`), and `get_mode` joins them as an alias of `Inverter::mode`. The prefix marks the cost: `get_*` performs
  a hardware read, while the same-named accessors on `Telemetry` are free
  field reads.

### Fixed

- docs.rs failed to build 0.1.0: the `doc_auto_cfg` nightly feature was
  removed in Rust 1.92 (merged into `doc_cfg`), and the attribute is only
  active under docs.rs's `--cfg docsrs`, so no other build saw it. The gate
  now uses `doc_cfg`.

## [0.1.0] - 2026-08-02

The initial release.

### Added

- The `Inverter` trait — `capabilities`, `read_telemetry`, `apply`, `mode` —
  with `InverterExt` conveniences: `charge`/`discharge`/`export`/`passive`
  and single-field telemetry reads.
- Command expiry: every accepted command reports how it
  will end (`Expiry`), and `Expiry::is_dead_controller_safe` separates a real
  one-shot inverter timeout from schedules and standing writes.
- Capability discovery before commanding: `Capabilities` with
  `read_only`/`writable` constructors, per-mode support checks, and a stated
  reason whenever writes are unavailable.
- Modbus transports behind the `serial` (RTU) and `tcp` (bridge) features,
  with retries, incremental frame reassembly, and short replies treated as
  errors rather than decoded as zeroes.
- A read-only FoxESS H1 G1/G2 driver (`foxess` feature) built on community
  register maps, and the H1 remote-control watchdog block recorded as data
  for a future verified write path.
- `MockInverter` (`mock` feature): a simulated battery with a simulated
  one-shot command timeout, driveable in simulated time through `advance`.
