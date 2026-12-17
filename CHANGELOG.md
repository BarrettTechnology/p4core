# Changelog

All notable changes to p4core are documented in this file. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/). p4core ships as a
wheel next to the apps that need it (the A/B test package carries both); an
app pins the version that has what it uses (puckutility 1.4.3: `>=0.1.2`).

## [Unreleased]

## [0.1.6] - 2026-12-17

The p4core that puckutility 1.4.6 bundles (7df7440), with this version number.

### Added
- K64 external and output-side encoders (stm32 encoder plan step 7):
  - `actuator.outenc` reads and sets the output encoder (0x3033,1 = 2: RAIK045 / RAIK060 on the output shaft).
  - A new extended step, `output`, runs after the runout table:
    - It checks that the sensor reads. A RAIK060 that reports nE low has not been self-calibrated, and the step says so.
    - It checks the ratio and direction with PP moves that compare 0x60E4,1 with the motor's own travel. A reversed direction is corrected in 0x3033,12; a wrong 0x6091 fails the step.
    - It measures the backlash and suggests a deviation window.
    - On request, it records the zero and travel arc from a hand move with the drive off.
  - The firmware reads these settings at boot, so a change takes effect after the next boot.
- The NV backup list has the output-encoder rows (0x3033,11-17) and the A/B cross-check window (0x3036,5). There is no velocity-source row: velocity is always the SPI observer's (0x606A was removed, stm32 encoder plan step 6).
- K64 templates (P4-16, P4-37, P4-37-1323) carry the external-encoder, output-encoder and A/B rows (`config_csv.K64_ROWS`). They are `OPTIONAL_ROWS`, so older K64 firmware gets a note, not an error.
- The output zero and travel arc (0x3033,11/16/17) are `BOARD_CALIBRATION`: no template carries them.
- The step is hidden where the firmware has no 0x3033 (STM32, 4.3.x): `firmware` feature `output_encoder`, probed on every firmware.
- `Session(tune_encoder_filter=False)`: the encoder step leaves 0x3013,6 as the configuration set it and tests the encoder at rest against that filter's limit. `Session(fold=False)`: the slope step measures the slope and folds nothing into the drive-gated offset register. Both default on; Puck Utility 1.4.6 and P4 Checkout turn both off.

### Changed
- Every EDS in `data/` is CRLF (`flashloader.eds` was LF). `tests/test_eds_crlf.py` enforces it, and `.gitattributes` marks `*.eds -text` so git never converts them.
- Chip code 3 is an external MA900B (`config_csv.ENC_CHIPS`, `encfilter.CHIPS`). Its filter is 0x3013,6, as for the MA736 (stm32 38a1541: FILT 0x11, FW << 4, tau = 2^FW us). The `encoder` step chooses it by the same lag budget (FW 9, 512 us) and applies it live in IDLE; `tracking_model` gives its datasheet model. The step leaves an external MagAlpha (0x3033,1 = 1) alone, because the firmware never writes one.

### Fixed
- The encoder filter step uses the chip the firmware identified (0x3013,12) for every model, not only MA736 boards. A P4-16 rev 3 keeps product code 5707 but has an MA735, so the step wrote the MA782's 0x70 and the firmware refused it (SDO abort 0x06090030). Unidentified boards still go by the product code.
- The current-sense gain window is 4096 ±410 (±10 %), matching firmware 5.1.1's `ISENSE_GAIN_TOL`. A P4-16 rev 3 calibrates its beta channel at about 3845, which ±200 refused.
- Config load: when a CSV changes the encoder source (0x3033,1), its encoder filter row (0x3013,6) is written after the reboot, then saved with a second reboot. The firmware checks the filter against the chip it found at boot, so an ECX CSV (external MA900B, 0x90) loaded onto a puck that booted on its MA735 had the filter refused and the MA900B ran on 0x66.

## [0.1.5] - 2026-12-03

### Changed
- `data/puck4.eds` is the firmware 5.0.10 EDS (header only; the objects and the NV list are as 5.0.9).

### Fixed
- `set-id --pdo-ids predefined` now also moves a PDO that is still on its own predefined function code but names another node, e.g. node 2 with 0x205/0x185 left by a stale node ID of 5. It used to move only PDOs keyed to the node's own ID or to 127, and reported "already predefined" for the rest. Cross-links (a PDO on another function code) are still left alone, and `follow` is unchanged.

## [0.1.4] - 2026-12-02

### Added
- `LICENSE` (BSD 2-Clause) and `p4core.licensing`: the third-party notices for what PyInstaller bundles into an app (Bailey, feature/licensing).
- `guide/`: builds an app's guide PDF from Markdown, with screenshots and callouts (Bailey, feature/guide-builder).

### Changed
- The actuator calibration no longer changes any loop gain. The friction step used to rescale the velocity Kp/Ki to each drag's J (with no prompt under a script), so repeat calibrations of one actuator left it with different gains and different performance. That rescale is now p4sysid's (pucktuner): `steps._r_friction` takes an `after_drag` hook between the drag and the Coulomb feed-forward, and p4sysid's friction step uses it.
- The default actuator calibration (`plans.ACTUATOR`) is now steps 1-4: encoder, bias, gain, electrical zero + winding order. The new `plans.EXTENDED` adds current-sense slope and fold, runout, friction and cogging, and `PLANS['extended']` ("Extended Calibration") runs all eight. Without slope and fold, the slope and fold already on the drive are left as they are.
- Current-sense slope and the offset fold are one step, `slope` ("Current-sense slope and fold"): the sweep, then its drive-on baseline folded into the drive-gated offset register. `fold` and `offset-fold` are aliases for it. p4sysid keeps them as two steps (Settling's prefold sits between them, and both re-run after a PWM change).
- A failed refinement step (latency, filter_select, friction, cogging, observer, velocity/position refine, settle_ki, i_cont) no longer stops the run: it is reported, the drive keeps working on its previous value, and the next steps run. A failed identification or calibration step, a CAN fault or a failed save still stops it. On a stick-slip gearbox (P4-32 BO3518) a slipping drag stopped two of three full runs before any loop was refined.

### Fixed
- Cogging on a stick-slip actuator: a capture that stick-slips is taken again with the velocity loop held stiffer (Kp x2, x3, x4, with Ki at least 0.07 x the stiff Kp), and the gains are restored either way.
- `config_csv` refuses a hex value in a REAL32 cell instead of loading its bit pattern as a number.
- A slow drag no longer trips the drive's dead-man. One drag step is a single arm, and a ramp longer than INJ_MAX_MS (5 s) let the firmware time the injection out; that read as a pull-out, and each halving of the acceleration made the ramp longer still, so the step failed "even after 2 halvings" (the 200 -> 1000 rpm step ramps 4.2 s at 20 rad/s^2). Each wait now re-arms the same target every 2.5 s (`DRAG_KEEPALIVE_S`); the firmware keeps the field's speed across the re-arm and only restarts the timer.

### Removed
- `p4core.tuning` (pucktuner's gain design and PWM selection) is now `p4sysid.tuning`. Gain design belongs to p4sysid alone.

## [0.1.3] - 2026-11-20

### Changed
- The EDS is firmware 5.0.9's. The NV list adds `0x3017,8` (field weakening on/off) and `0x3017,9` (overmodulation), both saved since 5.0.8.

### Fixed
- A save from a K64 drive left enabled in IDLE is no longer refused. An enabled K64 holds the bridge on in IDLE (the active short), so 5.0.7+ refused the save (0x08000022) and `in_pre_op` gave up because the outputs read as on; the current-sense bias step failed this way. A drive enabled in IDLE is now shut down (controlword 0x06) and saved through PRE-OP. A drive enabled in any other mode is still refused.
- The drag fit no longer rejects a slow cruise as standstill. With the drag stream at one frame per 1 ms SYNC, each speed was a one-frame difference, where a count is 1.5 rad/s, so a 6 rad/s cruise that read 2 counts in one frame fell under the 5 rad/s guard; friction calibration failed with "only 0 usable drag windows" (WAM4 at 5 kHz control). Speeds are now taken over 5 ms.
- The friction step no longer saves a drag fit its own measurements contradict. On the WAM4 (J 1.0e-4 kg.m^2, Tc 24 mN.m) the stiff 1 A drag spring let the steps run at 500 rad/s^2: the fit read J -7.3e-5 and Tc 0.46 N.m and crashed storing the negative J ("Value does not fit in specified type"); at 250 rad/s^2 both runs agreed with each other at J -34 % and Tc x2, and under `-y` that J was saved and the velocity gains rescaled to it. Now:
  - a drag run whose J is not positive, or whose full-current J is more than 30 % off the half-current run's (`DRAG_J_RETRY`), starts the staircase again at half the acceleration, or at half the coast's Tc/J when that is lower (`estim_drag(friction_accel_rad_s2=)`), at most `DRAG_RETRIES` times. The 500 rad/s^2 ceiling stays: the P4-42 and GL40 drags fit within 1 % at it;
  - a drag J that is not positive, or outside `J_AGREEMENT` (20 %) of the coast's, fails the step: J, Tc/B and the velocity gains are left as they are. It used to be a warning.
- A motor thermistor the drive is not configured for is no longer read as 0.0 C. With 0x3026 (divider, beta, R at base) blank the firmware's conversion is 0/0, which the K64 reports as exactly 0.0 C, a plausible temperature; Rs was then referred to 0 C, or (once the DSP ran 45 C warmer) the DSP stood in for a connected thermistor. That reading now counts as no thermistor (`therm_unconfigured`), and the commission start check warns. The P4-37 templates gain the thermistor rows: the board's 3010 ohm pull-up, with the NTC's beta and resistance left 0 for the motor's CSV (WAM4: US Sensor 203JL1A, 3892 / 20000).

## [0.1.2] - 2026-11-13

### Changed
- NV writes go through NMT PRE-OPERATIONAL when the firmware asks for it. 5.0.7+ refuses 0x1010, 0x1011, 0x21B0 and 0x3005,2 writes outside PRE-OP with 0x08000022. On that abort with the outputs off, `nvsave.in_pre_op()` sends the node to PRE-OP, writes again, waits for the commit and starts it again. The saves, the 0x1011 restore in `wipe-nvm`, `set-id`'s NetCfg and a CSV's node-ID row all use it. A node already in PRE-OP, and older firmware, see no NMT traffic.
- The EDS is firmware 5.0.7's.
- `serial --set 0` is allowed: 0 is a serial like any other. Only 0xFFFFFFFF (the erased word, what 4.3.x and 5.0.6+ read when no serial is programmed) shows as "not set" and is refused.

## [0.1.1] - 2026-11-12

### Added
- `set-id --pdo-ids predefined`: also moves the PDO COB-IDs keyed to node 127 (factory configuration) to the puck's ID, keeps bit 31, and saves communication. With no NEW_ID it fixes the current ID's PDOs without a reboot. The CLI lists each change and asks (`-y`). `ops.pdo_id_changes()` and `config_csv.pdo_cob_id_changes()` give the plan read-only.
- `serial [--set S]`: reads the serial number (0x1018,4) or writes it with the firmware's serial key, reads it back and saves it. 0 and 0xFFFFFFFF show as "not set" and are refused.
- CI: `make test` on every push and merge request.

### Changed
- The EDS is firmware 5.0.6's.
- `--id N` asks that node only (one 0x1000 upload) instead of scanning the bus; commands without `--id` or with `--all` still scan.
- `config_csv.remap_pdo_cob_ids` changes a valid PDO's identifier through invalid (0x80000000 | new, then new), which 5.x requires; takes `from_ids`; saves only when something changed.
- Calibration: friction asks before rescaling the velocity gains (old and new shown); cogging is a refinement (a poor result keeps the old table as a warning); a CAN fault during a capture is named as one.

### Fixed
- Saves wait for the commit (0x1010 save-pending bit) so a reboot right after one keeps it; a save refused while the drive is enabled raises `SaveRefused` ("disable the drive before saving"). Save.Single goes through the same path, and the bias calibration saves after returning to IDLE.
- `make_network`: sends wait up to 0.5 s for transmit-queue space, so a CANable's full queue no longer turns a scan into "No Pucks Found".

## [0.1.0] - 2026-11-06

First wheel, shipped in the A/B test package (ab-testing-20261106).
