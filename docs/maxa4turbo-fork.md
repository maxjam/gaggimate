# GaggiMate fork "maxa4turbo" (Gaggia Classic Pro E24 × Velofuso)

**Name.** From release 15 on this fork is called **maxa4turbo** (repo `github.com/maxjam/gaggimate`, branch `maxa4turbo`): version string `v1.99.0-maxa4turbo.N`, files `gaggimate-controller-maxa4turbo.N-j5-scale-j4_…bin` and `gaggimate-display-maxa4turbo.N_…bin`. Releases 1–14 went out as `meterlink.N`; that name is gone because it read like the firmware of the flow-meter board, which is a different thing (`digmesa-flow-display`, its own version numbers, untouched by the rename). The release numbers carry on: `maxa4turbo.15` is the first one under the new name. The same code was built twice before the name settled, as `meterlink.15` and as `maxjam.15`. Sections below that describe an older package keep the names that package had.

Three pieces of firmware (Pro, GaggiMate display, meter board), one serial cable between the Pro and the meter board.

| Part | What it is | File |
|---|---|---|
| **Pro controller fork** | GaggiMate controller firmware (base: master `b78beee`, Oct 18 2026) with a serial link to the meter board and flow phases closed loop on the measured ml/s. Version string `v1.99.0-meterlink.7`. | `controller/gaggimate-controller-meterlink.7-j4_*.bin`, `…-j5_*.bin` |
| **Display fork** | GaggiMate display firmware from the same source (same nightly base) with two changes: every shot in GaggiMate's shot history also records **pump power %** (line *Pump Power* in the Shot History chart and in the Shot Analyzer, `pp` in the exported shot JSON), and the **idle pressure release** (meterlink.8: a short pulse of the brew valve when the machine is idle and the trapped circuit pressure is above a threshold; four settings on the Machine tab). Version string `v1.99.0-meterlink.8`. | `display/gaggimate-display-meterlink.8_*.bin` |
| **Meter board v1.7.7** | Your `digmesa-flow-display` v1.6.4 plus the serial link, a cap of 20 shot logs (oldest deleted first, also applied at boot), the pump dead-zone setting, the Pro's pump diagnostics (with heater output and boiler temperature) in every shot log, shot logs only for GaggiMate shots, kept until 20 s after the brew valve closes, written to flash while the pump is off and only when *Save shot logs to flash* is on (default off: nothing written, the page chart still works). Display, Decent Scale emulation and BOOKOO pass-through are unchanged. | `meter/digmesa-flow-display_v1.7.7_*.bin`, `meter/digmesa-flow-display.ino` |
| **Calibration profiles** | Test profiles for the needle-valve rig: `cal2-*` for the pump model (see *Pump model calibration v2*), `cal-*` (first set, see *Calibration runs*). | `profiles/cal2-*.json`, `profiles/cal-*.json` |
| **Source** | Controller fork as a git patch (the fork's commits on upstream `b78beee`); meter sketch as .ino + the patch script that produced it from v1.6.4. | `source/` |

## Read this first

1. **Display firmware must be the nightly build (Oct 18 2026 or later).** The fork is built from master, BLE protocol version **8**. The stable 1.9.0 display speaks protocol 5 and will show *"Version mismatch, update display"* and refuse to control. Switch the display to the nightly channel before flashing the controller.
2. **The BOOKOO path does not change.** The meter board still shows up as *Decent Scale FM* and relays the BOOKOO cup weight. Nothing to reconfigure.
3. **Flow phases need the meter.** With the link down, a flow phase runs the pump at 0 — on purpose, no fallback to the pump model. Pressure and power phases work as stock whether or not the meter is connected. So flash the Pro fork, then check the link status before brewing a flow profile.
4. **Don't press "Update controller" or "Update display" in the GaggiMate web UI** unless you want stock back. The controller reports `v1.99.0-meterlink.7`, the display `v1.99.0-meterlink.8`, both higher than any 1.9 nightly, so the UI should not offer an update.
5. **Rollback:** stock controller and display from the GaggiMate web flasher (nightly); meter board back to the v1.6.4 UPDATE bin. Shots recorded by the display fork still open in the stock web UI (pump power shows up there as an unnamed extra field, `unknown_20`, and isn't drawn).

## Which controller build

| Build | Meter on | Alba | Hardware scale (HX711 on J5) | When |
|---|---|---|---|---|
| `controller-maxa4turbo-j4` (was `meterlink-j4`) | **J4** (RX gpio44 / TX gpio43) | must be **off J4** — the plan's Y-harness with the Alba on the meter board (meter v1.7 does **not** drive the Alba yet; see "Not in this version") | stock, works | the all-wired plan |
| `controller-maxa4turbo-j5` (was `meterlink-j5`) | **J5** (RX gpio18 / TX gpio17) | stays stock on J4 | **disabled** (pins are the UART) | **start here**: nothing else moves, closed-loop flow today |

Recommendation: **J5 now.** The Alba stays where it is, the BOOKOO stays, you get flow control. Move to J4 when the scale board exists and the Alba moves onto the meter board.

## Wiring (J5 build)

Three wires, 3.3 V on both ends, **1 kΩ in series on each data line** (the meter board is USB-powered and can be on while the Pro is off).

| Meter board header | | Pro J5 (5-pin JST PH, order `+5V, SCK, DT1, DT2, GND`) |
|---|---|---|
| **TXD** (GPIO43) | → via 1 kΩ → | **DT1 / "SDA"** = gpio18 (Pro RX) |
| **RXD** (GPIO44) | ← via 1 kΩ ← | **SCK / "SCL"** = gpio17 (Pro TX) |
| **GND** | — | **GND** |

Leave J5 `+5V` and `DT2` empty. If the link stays silent, TX/RX swapped is the first thing to check.

J4 build: same three wires into J4 (`GND, RX, TX, +5V` as printed): TXD → J4 **RX**, RXD → J4 **TX**, GND → GND, `+5V` untouched. The Alba cable must be out of J4.

## Flashing

**Pro controller** (USB-C on the Pro, machine unplugged from mains, display can stay on):
- Chrome/Edge → https://espressif.github.io/esptool-js/ → Connect → add file `gaggimate-controller-meterlink.7-j5_BOOTSLOT+APP_flash-at-0xe000.bin` at address **`0xe000`** → Program. Don't tick *Erase flash*.
  Why 0xe000 and not 0x10000: the Pro has two app slots. Every OTA from the display flips between them, so a Pro that has been updated over BLE may be running from the second slot (`app1` at 0x340000). This file is the 8 KB boot-slot selector (points the bootloader back at `app0`) followed by the app at 0x10000, in one piece. It leaves the bootloader, partition table and NVS (BLE pairing, stored PID) untouched.
- `_UPDATE_flash-at-0x10000.bin` is the app alone: it only takes effect if `app0` is already the active slot — if the Controller Version doesn't change after flashing it, that's the reason; use the 0xe000 file.
- `_FULL_flash-at-0x0.bin` at **`0x0`** is the last resort (bootloader + partitions + selector + app). It also blanks the Pro's NVS, so the display has to be paired again (hold the steam switch while powering on to open the pairing window) and the controller's stored PID fallback is gone until the display sends settings.
- Alternative: PlatformIO `pio run -e controller-maxa4turbo-j5 -t upload` from the fork source (that flashes the selector too).
- Check: GaggiMate web UI → Settings → System & Updates → **Controller Version** must read `v1.99.0-meterlink.7`.

**GaggiMate display** (USB-C on the display's Waveshare board, same esptool page): `gaggimate-display-meterlink.8_BOOTSLOT+APP_flash-at-0xe000.bin` at **`0xe000`**, don't tick *Erase flash*. Same reason as on the Pro: the display updates itself over the air into its second app slot, so the boot-slot selector has to come along. It writes nothing past the app, so profiles, shot history (LittleFS at 0xc90000) and settings/Wi-Fi (NVS) stay. `_UPDATE_flash-at-0x10000.bin` is the app alone (only if app0 is already active). No FULL image for the display on purpose: it would blank the display's settings. Check: **Display Version** reads `v1.99.0-meterlink.8`; Settings → Machine has *Idle Pressure Release* (on, 3 bar, 300 ms, 60 s); the next shot's chart in Shot History and in the Shot Analyzer has a *Pump Power* line (0–100 % axis on the right; in the Analyzer it can be toggled in the legend, and the analysis table has an *Avg. Pump Power* column per phase). Older shots load as before, without that line.

**Meter board**: `digmesa-flow-display_v1.7.7_UPDATE_flash-at-0x10000.bin` at **`0x10000`**, same as every update so far. Wi-Fi, calibration and the BOOKOO setting are kept. Shot logs are **off** after this update: meter page → Shot logs → *Save shot logs to flash* before calibration runs and tests. (`_FULL_flash-at-0x0.bin` at `0x0` only if you want to start from scratch; that wipes the shot logs.)

## Checking the link (before coffee)

1. Meter board web page `http://flowmeter.local` → new card **GaggiMate Pro link**: *"● Pro connected"* means the Pro's heartbeat arrives. *"nothing from the Pro"* with lines sent counting up = the Pro isn't answering (wrong build on the Pro, or RX/TX swapped).
2. Pro USB console (115200): type `S` → the status now has a **Meter link** block: `Link: up, flow data: fresh`, measured flow, line counters, flow-loop state and gains. `G` prints the gains; `G 0.05 0.15 20 0 4 3 1.5` sets them until the next `$G` from the meter board (≤ 5 s) — so tune on the meter board's page, not here.
3. Run water through the meter (open group, power/pressure mode): the GaggiMate chart's **pump flow** must now be the meter's number (it was the model before). `water pumped` is now metered volume.
4. First flow profile on the needle-valve rig: target 2 ml/s, 9 bar ceiling, valve nearly closed. Expect: flow comes up within ~1 s, pressure climbs, the ceiling PI takes the pump just before 9 bar and holds 9.0 ± 0.2 bar without stalling 2 bar low (the stock bug) and without dropping to 5–6 bar (the meterlink.1 bug, shot 292). Open the valve: flow back to 2 ml/s, pressure drops. Then pull the Digmesa signal wire with the pump running in a flow phase: the flow loop sees 0 and pushes, the ceiling still holds; expect one overshoot of up to ~2 bar before it settles on 9 (the ceiling PI's integral bleeds it off over ~20 s; a higher *lim kp* shortens that).
5. Pull the meter's TXD during a flow phase: pump stops within 0.5 s, controller log says `FLOW FAULT`. Plug it back: the phase resumes. The display just shows 0 flow / 0 pump power during the fault — a proper on-screen message needs a display fork, not included.

## How the flow loop works

- **Inner loop** (60 Hz): pump duty = `startDuty` (pre-load) + `kp·(target − measured)` + `ki·∫(target − measured)`, clamped 0..100 %, integration frozen against the limits. Plant gain is ~0.3 ml/s per 1 % duty on the Velofuso.
- **Setpoint slew** `ramp` (ml/s per s): the target moves at most this fast, so a phase change or profile ramp doesn't kick the pump. A new flow phase starts from the flow that is actually running.
- **Pressure ceiling** (override PI, since meterlink.2): the phase's pressure setpoint, or **10 bar when the phase gives none** (since meterlink.7: a meter reading nothing in a phase without a ceiling used to end in the pump at 100 % bouncing off the hard cutoff; now it ends in a held 10 bar; a flush at 15 ml/s sits at 3–4 bar and never meets it). A second PI on `ceiling − pressure` (pressure looked 0.5 s ahead on its slope; 0.25 s up to meterlink.6) proposes a duty too, and the lower of the two duties runs the pump: `limKp` in % duty per bar, `limKi` in % duty per bar per second. Both integrals are kept as reset feedback, i.e. each relaxes toward the duty actually applied, so the one not in charge sits right above it and takes over without a bump; neither can wind up. Stock did `min(flowDuty, pressureDuty)` with a zeroed integrator, which is why flow phases stalled ~2 bar under the limit.
- **Slip band guard**: on the Velofuso about 55–60 % duty at 9 bar only covers slip. When the pump already delivers nothing (meter < 0.05 ml/s) and the puck is visibly draining the pressure (falling > 0.1 bar/s), the ceiling integral stops going down, so the pump is never parked deep in the slip band and the pressure lands on a lowered ceiling without undershooting. meterlink.1's backstop did exactly that parking (bleed and cut on the flow integral), and shot 292 dipped to 6.5 and 5.3 bar in a 2 ml/s phase with a 9 bar ceiling because of it.
- **Pump dead zone** (`deadzone`, meter page *dead zone %*, since meterlink.3 / meter v1.7.2): the pump power below which the pump stops turning. The two PIs then work on the range above it: pump power = deadzone + u·(100 − deadzone) %, so the loop never parks the pump where it doesn't turn and has to restart it (the on/off cycling of flush 295 at 2–5 ml/s and 0.4 bar). Since meterlink.4, u = 0 is the pump's **slowest speed, not off**: a flow target below what the pump gives at its slowest speed (1.1–1.2 ml/s at 10 % on an open group, measured in shots 297/298) runs the pump at that speed — a bit more flow than asked, but steady — instead of switching it on and off around the target (the first seconds of flush 301). In a flow phase the pump then only stops for the pressure ceiling (its PI asking for nothing), the 12.5 bar cutoff, a zero target or stale meter data. Set the dead zone to the lowest power that still keeps the pump running (step the power down with an open group and watch where the flow stops). Default 0 = off (plain duty, u = 0 is off, same as meterlink.2). Flow phases only; pressure and power phases are stock.
- **Bumpless phase start**: a flow phase starts from the duty that was already running (a pressure phase holding 9 bar), not from `startDuty`, when that is higher. Since meterlink.7 the ceiling PI starts at the flow PI's first proposal, and its reset follows the applied duty within a few cycles while the flow PI is in charge (0.2 s before): up to meterlink.6 a flow phase that re-armed under pressure with the pump off (meter data back after a dropout, a flow phase after a zero-flow phase at 9 bar) handed the pump to the ceiling PI at once, which then climbed at ~5 %/s while the puck drained the pressure — 8.4 → 5.5 bar in the simulation, never back within 12 s; now 8.4 → 7.5 bar and back over 8.7 bar in under 4 s. A cold start with the pressure already past the ceiling does not pump until it is back under it.
- **Hard cutoff** 12.5 bar: the pump stops and (since meterlink.7) stays stopped for the rest of the phase (`$D` flag 16); the next phase runs again. The latch only arms once the phase has seen the pressure below 12 bar: at switch-on, while the boiler heats from cold, the water trapped between the check valve and the closed brew valve expands and the pressure builds to 12.5 bar, where the relief valve opens (12.5–12.8 bar on this sensor); it can build again later depending on the temperature. A flush or a shot started from that state reads the cutoff pressure until the open valve has vented it; the pump is held off meanwhile, as in meterlink.6, and the phase then runs. Flow phases only; pressure and power phases are stock, relief valve only.
- **ff** (0..1): optional pump-model feedforward on top. 0 = measured flow only (default).
- **Fail-safe**: no `$F` for 500 ms → duty 0, loop reset, `FLOW FAULT` in the log; resumes when data is back.
- **New gains take effect at the next flow phase** (meterlink.7), not in the middle of one: a dead-zone change re-maps the loop output to a different pump power and would jump the pump (0 → 25 % moved the duty 28 → 46 % in one cycle). The console and `$G` still accept them any time. A `$G` field left empty keeps the value in use (before: fell back to the compile-time default).
- **Telemetry**: `pump flow`, `water pumped`, the puck-flow/puck-resistance estimator and the heater's thermal feedforward all use measured flow while the link is fresh. PRESSURE and POWER modes are byte-for-byte stock logic (there's a test asserting pressure-mode output is identical with and without the link).
- **Diagnostics** (since meterlink.4): the Pro sends `$D` to the meter board 10 times a second — the pump power it sends, its pressure reading, the mode, the profile targets and the loop state. Since meterlink.6 also the brew heater output and the boiler temperature. Meter v1.7.3+ writes them into every shot log next to the metered flow (see *Diagnostics log*).
- **Idle pressure release** (display fork, meterlink.8): the water sealed between the pump's check valve and the closed brew valve expands as the boiler heats and holds the circuit at the safety valve's pressure — 12.5 bar on Max's machine, from the morning heat-up on and again within seconds of a shot ending (shot 304: 8.6 → 12.8 bar in 3.5 s). With *Idle Pressure Release* on (Settings → Machine), the display opens the brew valve for one short pulse (default 300 ms) whenever nothing is running, the machine is in a brew-temperature mode (never steam or standby) and the pressure is above the threshold (meterlink.8 also waited for the boiler to read under 100 °C; meterlink.11 dropped that, since after a shot it read 105 °C for ~20 s and the pressure reached the safety valve meanwhile) (default 3 bar), at most once per interval (default 60 s). During the pulse the boiler side vents into the group; when the valve closes the group drains to the drip tray through the valve's outlet (a spent puck may pass a few drops into the cup). The Pro sees it as a brew-valve open/close (`$B`, `$D` flag 1), so a pulse inside a meter log's 20 s tail shows up there. A sealed circuit gains bars per degree of boiler temperature, so the pressure can creep back over the threshold between pulses; the interval caps the clicking, a higher threshold avoids most of it.
- **Pump power in GaggiMate's shot history** (display fork, meterlink.5): the display records the pump power the Pro reports (it already arrives with every sensor update) as a 15th field of each shot sample, 4 times a second: field `pp`, % with 0.1 resolution, fieldsMask bit 20, record 32 bytes instead of 30. The shot history chart and (since meterlink.6) the Shot Analyzer draw it, and the shot JSON export has `pp` in every sample.

Defaults (`FlowLoopGains.h`, and the meter page's *Defaults* button): `kp 0.05, ki 0.15, start 20 %, ff 0, ramp 4 ml/s², limKp 3.0, limKi 1.5, deadzone 0` (the lim numbers kept their values in meterlink.2, so the meter board needs no update, but they now mean % duty per bar and % duty per bar·s). Chosen against a simulated Velofuso (your Oct-20 coefficients) with 150–500 ms pump lag, a Digmesa pulse meter and pressure noise: open-group step settles in ~0.5 s with < 0.1 ml/s overshoot; ceiling held within 0.1 bar, no dips on entering a flow phase at 9 bar, on stiff and soft systems, tight and choked pucks. limKp/limKi up to ~10 work too: faster on a soft system, slightly more ripple from sensor noise. Known trait with `ff 0`: while pressure is still climbing fast (≈1 bar/s) the flow trails the target by ~0.3 ml/s, because slip grows with pressure and the integral has to follow; it catches up once pressure levels off. If that bothers you: `ff 1` (adds the pump model as a head start, the measured loop still corrects it) or `ki 0.25`. If you see overshoot on step changes, lower `ki` first (0.10), then `kp`.

## The serial protocol

115200 8N1, ASCII, `$<type>[,<field>…]*XX\r\n`, XX = XOR of the bytes between `$` and `*`, two upper-case hex digits (NMEA style). Anything not a complete, checksummed line is dropped, so boot text on either side is harmless.

Meter board → Pro:

| Line | Rate | Fields |
|---|---|---|
| `$F,<ml_s>,<ml_total>,<seq>,<ml_s_display>` | 20 Hz | fast flow (150 ms window, for the loop), water since the last zero, sequence, the 0.5 s-window flow the screen shows |
| `$H,<uptime_s>` | 1 Hz | heartbeat |
| `$G,<kp>,<ki>,<start_%>,<ff>,<ramp>,<limKp>,<limKi>[,<deadzone_%>]` | at boot, every 5 s, on save | flow-loop gains (8th field from meter v1.7.2; missing or empty = unchanged since meterlink.7, applied at the next flow phase) |
| `$T,<mm>` | 4 Hz | tank distance — **not sent yet** (Alba not on the meter board in v1.7.x) |

Pro → meter board:

| Line | When |
|---|---|
| `$Z` | display tare (every process start and shot save). Zeroes the `$F` volume counter only; shot logs on the meter start from the BLE scale tare (see *Shot logs on the meter*) |
| `$B,<0|1>` | brew valve open/closed |
| `$L,<ch>,<brightness>` | LED command from the display (J4 build only; the meter counts them and ignores them) |
| `$H,<uptime_s>` | 1 Hz heartbeat, so the meter page can show "Pro connected" |
| `$D,<pump_%>,<bar>,<mode>,<target_bar>,<target_ml_s>,<ctrl_bar>,<ctrl_ml_s>,<model_ml_s>,<i_%>,<flags>,<heater_%>,<boiler_c>,<setpoint_c>` | 10 Hz, pump diagnostics (meterlink.4+; `heater_%` and `boiler_c` since meterlink.6; `setpoint_c` since maxa4turbo.21: the brew heater's setpoint, 0 = GaggiMate in standby; a meter board reads the fields it knows), see below |

## Shot logs on the meter (v1.7.4, v1.7.5)

A log opens when GaggiMate starts a shot: the display zeroes its BLE scale (the meter's *Decent Scale FM*) at brew start, the same moment the BOOKOO is tared. Water through the meter outside a shot — steam, hot water, a manual flush — no longer opens a log (up to v1.7.3 any flow did). The meter's screen still counts ml and seconds for any flow. Shot logs card on the meter page → *Also log flow outside GaggiMate shots* brings back the old flow-started logs (saved, default off).

How long a GaggiMate log runs (v1.7.5): with the Pro connected, the log follows the Pro's brew valve. It stays open while the valve is open, also through steps with no flow, and the file keeps everything up to 20 s after the valve closes, so the pressure after the shot is in it. Header line `# log_end=brew valve (...)`. Without the Pro the v1.7.4 rule applies: the recording ends 20 s after the flow stops, and the file keeps rows only up to 6 s after the last pulse (1 s without a BOOKOO). That rule cut the log of shot 303 at 66 s, when the pump stopped turning at 9 → 6 %, and the log of flush 302 6 s after the pump stopped.

## Diagnostics log (meterlink.4+ and meter v1.7.3+)

Every shot log on the meter board gets twelve more columns after `cup_g` (ten up to v1.7.3), from the Pro's latest `$D` (empty when none came in the last 0.5 s, e.g. with an older Pro build; `heater_pct` and `boiler_c` empty with a Pro before meterlink.6):

| Column | Meaning |
|---|---|
| `pump_pct` | pump power the Pro sends, % (the DAC level on the Velofuso: 5 V × % × max pump power) |
| `pressure_bar` | the Pro's pressure reading (averaged sensor, before the controller's Kalman filter) |
| `pro_mode` | 0 power, 1 pressure, 2 flow |
| `target_bar`, `target_ml_s` | profile targets: the pressure target (pressure phase) or ceiling (flow phase); the flow target (flow phase) or limit (pressure phase) |
| `ctrl_bar` | the setpoint the stock pressure loop is tracking (the profile target through its 1 Hz setpoint filter) |
| `ctrl_ml_s` | the target the flow loop is tracking (after `ramp`), flow phases only |
| `model_ml_s` | the pump model's flow at this power and pressure (`pumpModelCoeffs` / `pumpSlipCoeffs`): compare it with `flow_ml_s` to see how far the model is off |
| `i_pct` | integral part of the active loop, %: pressure phase = the stock I term (duty it adds); flow phase = the flow PI's integral (share of the range above the dead zone) |
| `pro_flags` | 1 valve open, 2 pressure ceiling holds the pump, 4 flow fault (meter data stale), 8 flow loop running, 16 hard cutoff tripped — pump off for the rest of the phase (meterlink.7+) |
| `heater_pct` | brew heater output, % (meterlink.6+) |
| `boiler_c` | boiler temperature as the sensor reads it, °C (meterlink.6+). GaggiMate shows it minus its *temperature offset*, so this column is higher than the GaggiMate chart by that offset |

The meter page shows the same live on the Pro link card (*Pro now: pump … % · … bar · heater … %*), and its shot chart draws pump power and pressure under the flow, with the flow target dashed. The timing is the meter's 10 Hz rows; the `$D` values are at most ~0.1 s older than the row.

## Calibration runs

Four profiles in `profiles/`, all for the needle-valve rig. Import them in the GaggiMate web UI (Profiles → import). Each run is an ordinary shot; the meter board logs everything — no notes needed. Keep the tank full (all seven runs use about 1.5 l) and something big under the rig.

| Profile | What it does | What it measures |
|---|---|---|
| `[Cal A] Power 100-8% down` | power steps 100, 90 … 10, 8 %, 5 s each, open loop. A step that reaches 10.5 bar is skipped. | flow vs power at whatever pressure the valve gives; where the pump stops |
| `[Cal B] Ceiling 9-2 bar, flow loop` | flow target 8 ml/s, pressure ceiling 9, 8 … 2 bar (first step 15 s, then 8 s) | pump power needed to hold each pressure at a given valve opening: the pump model's two curves |
| `[Cal C] Stock pressure 2-9 bar` | stock pressure phases 2, 3 … 9 bar, 6 s each | how the stock pressure loop drives the pump (the pulsing) |
| `[Cal D] Flow 0.5-4 ml/s` | flow phases 0.5, 1 … 4 ml/s, ceiling 9 bar, 6 s each | the flow loop across targets, including below the pump's slowest flow |

Order (fewest valve changes):

1. **A**, valve fully open.
2. **B**, setting the valve during the first step (9 bar) so the meter shows about **6 ml/s**; then hands off.
3. **B** again at about **4 ml/s**; then **D** without touching the valve.
4. **B** again at about **2 ml/s**; then **C** and **A** without touching the valve.

Then one normal shot of a real profile. Send the meter CSVs (`GM_…csv`); the GaggiMate shot files aren't needed for this. The CSVs give flow, pump power and pressure on one time base, which is what the new `pumpModelCoeffs` / `pumpSlipCoeffs` are fitted from.

The pump model is Q = d·(full(P) + slip(P)) − slip(P): straight in pump power d at each pressure P. Cal B gives, at each pressure, three (power, flow) points at three valve openings; the line through them is the model at that pressure (slope = full + slip, zero crossing = slip / (full + slip), the power that only covers slip). Cal A checks the result over the whole power range, including where the real pump isn't straight in d (the 34–40 % flat spot of shots 297/298).

## Pump model calibration v2 (Cal2 + `scripts/fit_pump_model.py`)

**Where the two coefficient fields act** (`PressureController.cpp`). Model: S(P) = slip polynomial (clamped ≥ 0), G(P) = *Pump Flow Coefficients* polynomial + S(P), flow = power × G(P) − S(P); P is the pressure the Pro reads, at the T after the hose and the meter.
- Pressure phases: only G(P) is used, and only in the convergence term (pump power per bar of error = 1.4 ml/bar × convergence / G). With the Oct 20 tune (`-0.00220,0.03818,-1.3725,23.655` / `0.00220,-0.03818,1.3725,6.325`) the cubic terms cancel, so G = 29.98 ml/s at every pressure: the loop gain is the same at every pressure. New coefficients change G, so the fit script also prints the convergence gain that keeps today's gain at 9 bar.
- Pressure phases with a flow limit (stock): the whole model sets the limit.
- Flow phases (this fork): the measured flow; the model only with `ff` > 0 (default 0) and in the `model_ml_s` log column.

What the data says about the Oct 20 tune: on the open group (shots 297/298, 0.3–1.3 bar) it predicts no flow below 22–27 % power (depending on the pressure), while the meter measured 1.1 ml/s at 10 % and 4.4–4.8 ml/s at 22 % (RMS error 3.7 ml/s over the 21 steps). The same two runs also bound what any fit can reach: at the same power and nearly the same pressure, run 297 (stepping down) and run 298 (stepping up) differ by up to 0.5 ml/s. Some of those 4 s steps were still drifting, so the Cal2 steps are 10–12 s and one run is repeated to measure the real scatter.

The fit uses the pressure the Pro reads, so the pressure drop across the check valve, the 12" silicone hose and the meter is folded into the coefficients. The hose's give only slows the settling after each step; the script only takes steps that have settled. After any plumbing change between the pump and the pressure sensor, run the calibration again.

**Runs** (needle-valve rig, a container for 0.6 l on the BOOKOO, tank refilled before each run, about 3 l in all). Import the three `profiles/cal2-*.json`.

1. `[Cal2 0] Valve open, power 40-8%`: valve fully open.
2. For **6, 4, 2.5 and 1.5 ml/s** in turn:
   - `[Cal2 1] Set valve, ceiling 9-2 bar`: during the first 20 s (9 bar) turn the valve until the meter shows that flow, then hands off;
   - `[Cal2 2] Power 100-8%, 10 s` straight after, valve untouched.
3. `[Cal2 1]` once more without touching the valve (still at 1.5 ml/s): the repeat run.

Then meter page → Shot logs → *download all (one CSV)* and send `flowmeter_all.csv` (or the ten `GM_…csv`). `[Cal C]` / `[Cal D]` from the first set still check the pressure and flow loops; Cal A and B are replaced by Cal2 for the fit.

**The fit** (`python3 scripts/fit_pump_model.py flowmeter_all.csv`): cuts every run into its steps, keeps the last 4 s of each step that has settled (pressure slope ≤ 0.05 bar/s, flow first half vs second half within 5 %, pump power spread ≤ 1.5 %), flow = pulses counted over those 4 s. It fits flow = power × G(P) − S(P) for every degree of G and S up to the firmware's cubic, and for G held constant (today's structure), and picks the simplest one that is within 5 % of the best **leave-one-run-out** error, i.e. how well it predicts a run it was not fitted on. Output: the two coefficient strings to paste, G at 0/3/6/9 bar, the convergence gain that keeps today's 9-bar loop gain, every point with the error of the new and the current coefficients (evaluated exactly like the firmware, with the rounded numbers), BOOKOO g/s vs meter ml/s per step (a check of the meter's pulses per litre), and the repeatability from the repeat run. No model gets below that last number.

## CAN pump drive (maxa4turbo.15, speed control since maxa4turbo.16)

The Velofuso pumps run on a Flipsky Dual FSESC6.7 Plus (VESC firmware 7.00). Up to meterlink.14 the Pro told it how fast to turn with a voltage: Velofuso adapter on J6 → divider → Flipsky ADC1, ADC app. maxa4turbo.15 can talk to the Flipsky over CAN instead: the Pro sets the duty directly, reads both sides back and stops the pumps when one of them stalls, runs hot, reports a fault or stops answering. Build `controller-maxa4turbo-j5-scale-j4` has it (`-DVESC_CAN=1`); source `lib/GaggiMateController/src/peripherals/VescCan.{h,cpp}` (TWAI driver) and `VescCanLogic.h` (frames and stop rules, tested in `test/test_vesc_can`).

**Which drive runs is decided at power-on.** The Pro looks for the Velofuso adapter on J6 (the XL9555 at I²C 0x26, asked three times). Adapter found: analog output through the adapter, exactly as meterlink.14, CAN not started. No adapter: CAN. So the same firmware can be flashed before the hardware swap. The controller's USB log says which one it picked (`No Velofuso adapter on J6: pump drive is the Flipsky over CAN` / `Velofuso adapter found on J6: analog pump output`).

**Wiring** (adapter, divider and capacitor removed):

| Pro J6 (1×10) | | SN65HVD230 module | | Flipsky CAN port |
|---|---|---|---|---|
| pin 3, +3.3 V | → | 3V3 | | |
| pin 9, GND | → | GND | | |
| pin 4, GPIO13 (CAN TX) | → | TX (CTX / D) | | |
| pin 5, GPIO12 (CAN RX) | ← | RX (CRX / R) | | |
| | | CANH | twisted pair | CANH |
| | | CANL | twisted pair | CANL |
| pin 10, GND | → | | | GND |

TX to TX and RX to RX (the module's labels are the MCU side), not crossed. J6 pins 1–2 (+5 V) and the Flipsky's CAN 5 V pin stay unconnected. 120 Ω termination jumper on the module on. The Flipsky's CAN pin order is not printed; meter it before plugging in.

**VESC Tool, both sides** (App Settings → General): *APP to Use* = No App. *CAN Baud Rate* CAN_BAUD_500K, *CAN Mode* VESC. *VESC ID* 18 on side 1, 19 on side 2. Under *CAN Messages Rate 1*: *Can Status Rate 1* = **50 Hz** with *Status 1* ticked; under *CAN Messages Rate 2*: *Can Status Rate 2* = **10 Hz** with *Status 4* and *Status 5* ticked (the Hz field is the one named "Can Status Rate"; at 1 Hz every pump run ends in *no data* within a second). *Timeout* 1000 ms, *Timeout Brake Current* 0 A. Motor Settings → General → Advanced: *Minimum Current* 0.05 A, *Fault Stop Time* 1500 ms (so the 200 ms fault poll sees a fault before the VESC clears it). Side 2 must not get side 1's app XML as it is: it carries ID 18.

**VESC Tool, for speed control** (maxa4turbo.16, Motor Settings; side 1 now, side 2 when pump 2 goes in): FOC → Field Weakening: *Field Weakening Current Max* 6 A, *Field Weakening Duty Start* 80 %. PID Controllers → General: *Allow Braking* off; *Ramp eRPMs per second* decides how fast the pump follows the pump power (default 25,000: 0 → 67,000 ERPM in 2.7 s; 100,000: 0.7 s); *Minimum ERPM* 900. General → RPM: *Max ERPM* 75,000 with *ERPM Limit Start* 90 % (at 80 % the current limit already folds back from 60,000 ERPM). Field weakening does nothing in duty control: firmware 7.00 runs it in current and speed control only (`motor/foc_math.c`, `foc_run_fw`).

**What goes over the bus** (500 kbit/s, 29-bit identifier = packet number << 8 | VESC ID, big-endian; the Pro's own ID is 42):

| Direction | Frame | When |
|---|---|---|
| Pro → VESC | `SET_RPM` (packet 3, int32 ERPM), ID 0x312 / 0x313 | **speed control** (maxa4turbo.16): every 20 ms while the asked speed is 1,000 ERPM or more; ERPM = pump power × *Maximum Pump Power* × *Pump Speed at 100 %* (67,000 ERPM = 9,571 RPM by default). 100 % = `00 01 05 B8` |
| Pro → VESC | `SET_DUTY` (packet 0, int32 duty × 100000), ID 0x012 / 0x013 | **duty control** (*Pump Speed Control* off; all there was in maxa4turbo.15): every 20 ms while pump power > 0; duty = pump power × *Maximum Pump Power* |
| Pro → VESC | `SET_CURRENT` 0 A (packet 1, 4 bytes), ID 0x112 / 0x113 | pump off: at once, then every 100 ms. Below the VESC's minimum current the PWM is off, the motor is released. Speed control also sends it while the asked speed is under 1,000 ERPM (released again under 950): below its own 900 ERPM minimum the VESC's speed controller holds duty 0, which shorts the phases |
| VESC → Pro | `STATUS 1` (packet 9): ERPM, motor current, duty | 50 Hz |
| VESC → Pro | `STATUS 4` (packet 16): FET and motor temperature, input current; `STATUS 5` (packet 27): input voltage | 10 Hz |
| Pro → VESC | fault request (packet 8: `2A 00 32 00 00 80 00`), ID 0x812 / 0x813 | every 200 ms |
| VESC → Pro | fault answer, ID 0x82A: `[VESC ID] 01 32 00 00 80 00 [fault code]` | on request |

Frames are sent single-shot, so nothing old is repeated after a bus fault. Pump 2 (ID 19) gets `SET_CURRENT` 0 A whenever it is not in use. After a bus-off the driver recovers and restarts by itself.

**Pump stops.** The pumps (both, always) go to 0 A and the display ends whatever is running when, on a pump in use:

| Stop | Rule |
|---|---|
| stall | speed control: 10,000 ERPM or more asked for (15 % of 67,000); duty control: commanded duty ≥ 15 %. Then \|ERPM\| < 200 for 500 ms without a break; not judged in the first 2 s after the drive switches on |
| hot | motor temperature (STATUS 4) ≥ the limit, default 80 °C (the VESC's own cutback starts at 85 °C); a side whose motor sensor is *Disabled* reports 0 °C and never trips |
| fault | fault code ≠ 0 in the fault poll |
| no data | the pump is being driven and no STATUS 1 for 500 ms (Flipsky off, cable out, status messages not set up or at 1 Hz) |

The stop holds until the pump power has been 0 for one second; with the motor still over the limit, or the fault still there, the next start stops again at once. Missing STATUS 4 or missing fault answers stop nothing (those checks then have nothing to judge; a stall is still caught by STATUS 1). If the Pro itself hangs, each VESC releases its motor after its own 1000 ms timeout.

On the display a pump stop is not a latched fault: the machine goes to standby with the reason on the standby screen (`Pump 1 stalled`, `Pump 1 motor too hot (82 C)`, `Pump 1 VESC fault 4`, `Pump 1 drive not answering`); tapping the screen (or changing mode in the web UI) wakes it as usual and clears the notice.

**Web UI.** Dashboard panel *Pumps* (added once before the shot controls; Dashboard Settings moves or hides it): per pump the state (OFF, RUNNING, STALL, HOT, FAULT, NO DATA, NOT USED), RPM (ERPM / 7, 14 poles), motor current, motor and FET temperature, input voltage and current, the duty each VESC reports (row *Duty %*, maxa4turbo.16: 95 % with the RPM still rising is field weakening at work), fault code and name; in the header the speed being asked for (*Target … RPM*; in duty control the duty being sent); the last pump stop. Settings → Machine → BLDC Pump Settings: *Second Pump (CAN)* (off; with it on, ID 19 gets the same duty and is checked too — leave it off until pump 2 is wired, or the first shot stops with *no data* on pump 2) and *Pump Motor Temperature Limit* (80 °C, 40–120, 0 = no check). Since maxa4turbo.16 also *Pump Speed at 100 %* (67,000 ERPM, 10,000–75,000; the upper end keeps the motor's back-EMF under the 12 V supply and is the VESC's own Max ERPM) and *Pump Speed Control (CAN)* (on; off = duty control as in maxa4turbo.15; a change waits until the pump is off). *Maximum Pump Power* scales the speed as it scaled the duty.

**USB console.** `S` has a block *CAN pump drive*: bus state, frames in/out, frames nobody acknowledged, the drive mode with ERPM (or duty) asked/sent, per pump every reading and its frame count, and the last pump stop.

**What pump power means now, and what to re-check.** With the adapter a pump power % went through the divider and the ADC app; in maxa4turbo.15 it was the duty; since maxa4turbo.16 it is a **speed**: % × 670 ERPM (at 67,000), held by the VESC whatever the pressure, where a duty let the pump slow down under load. Everything tuned on the old meaning has to be looked at again on the needle-valve rig before a real shot: (1) *Pump Speed at 100 %*: run 100 % on the open group; if the panel's RPM stops short of the target with *Duty %* at 95, the motor has no more to give: set the field to the speed it reaches (or raise *Field Weakening Current Max*), so the top of the power range is not dead and the speed controller is not held in saturation. (2) Meter page *dead zone %*: the pump now turns from 1.5 % (1,000 ERPM); the dead zone can come down to the lowest % with a steady RPM in the panel. (3) Flow-loop gains (`kp`, `ki`, `start %`, `limKp`, `limKi`) and the BLDC pressure gains (commutation, convergence, integral): the pump answers a power change through the VESC's speed controller and its ramp now; if flow or pressure hunts, first raise *Ramp eRPMs per second* in VESC Tool (25,000 → 100,000), then lower the gains. (4) *Minimum Pump Power* and the pump model / slip coefficients (pump flow shown without the meter) describe the old duty behaviour. *Pump Speed Control* off brings the maxa4turbo.15 behaviour back without flashing.

## Bluetooth host task stack (maxa4turbo.17)

**What happened on maxa4turbo.16.** The display came up and kept returning to *Waiting for controller*. The Pro's USB console showed a normal start, `Client connected`, `mtu update event`, `subscribe event`, and right after that `Guru Meditation Error: Core 0 panic'ed (Unhandled debug exception). Debug exception reason: Stack canary watchpoint triggered (btController)` and a reboot, again at every connect.

**Which stack.** The crash is in the scheduler (`vTaskSwitchContext`), a few instructions after it has set the next task, and the message takes its name from that. So `btController` (the radio's task) is the task being switched *to*. The stack that ran out belongs to the task being switched *from*: NimBLE's host task, `nimble_host` (4,096 bytes, core 0). The path below adds up to the stack depth in the crash dump.

**Why.** Everything NimBLE-Arduino calls back runs on the host task. A frame from the display takes this path there, and the switch to the radio's task comes at its deepest point, when the acknowledgement is handed to the radio:

| On the stack | Bytes |
|---|---|
| Reserved at the top by the FreeRTOS port (coprocessor state) | 316 |
| NimBLE receive path, down to NimBLE-Arduino's write callback | 640 |
| The write callback's copy of the value (the characteristic allows 512 bytes) | 512 |
| `BleServerTransport::onWrite()` → `Endpoint::handleData()` | 352 |
| `Endpoint::sendAck()` | **848** |
| Notify path down to the HCI send | 464 |
| HCI send (256-byte packet buffer) and the hand-over to the radio's task | 528 |
| **Total** | **3,660**, plus about 160 in small frames not listed. Crash dump: 3,812 to 3,840 |

`sendAck()` built the acknowledgement in a whole `Frame` as a local. A `Frame` holds 6 payloads, and a payload is as large as the largest message, which is `VescStatus`. The three fields maxa4turbo.16 added to `VescStatus` took it from 112 to 124 bytes, the payload from 116 to 128 and the `Frame` from 708 to 780. That left 256 to 284 bytes when the radio's task took over, and the switch itself needs about 300 (interrupt frame 192, scheduler 48, its callees). maxa4turbo.15 had about 70 bytes more at that point and got through.

**What maxa4turbo.17 changes** (controller only):

- `Endpoint::sendAck()` writes the acknowledgement's one field straight into its 16-byte buffer: 80 bytes of stack in place of 848. The bytes on the link are the same: checked on the PC for every id from 1 to 3,000,000 and in steps up to 4,294,967,295 against the old encoding, and decoded back (`10 01` for id 1).
- `CONFIG_BT_NIMBLE_HOST_TASK_STACK_SIZE=8192` in `[maxa4turbo_ble]` (`platformio.ini`), in all three controller builds. The path above is 2,890 bytes now. The deepest one on that task is now the sending of the next queued frame when an acknowledgement from the display comes in (the Pro sends from whichever task asks; `Endpoint::pumpLocked()`, 368 bytes): about 3,400. Both on a stack of 8,192.
- The Pro's USB console prints `Bluetooth stacks, most used so far: NimBLE host task … of 8192 bytes, controller task … of 4096 bytes` once after start and again whenever one of the two has grown by 64 bytes or more (checked once a second). The same figures are in the `S` status. Expected for the host task once frames go both ways: about 3,700 (the deepest path plus the task switch). With the old `sendAck()` it would read about 4,100.

**Display.** Not changed, it stays on maxa4turbo.16. Its host task has the same 4,096 bytes and the same `sendAck()`, but no 512-byte copy on the way in: 3,084 bytes on its path, so about 850 are left at the deepest point where the Pro had 270, and the task switch needs about 300. The new `sendAck()` is shared code and reaches the display with its next build (768 bytes less on that path).

**For protocol changes.** `Frame` is also a member of `Endpoint` twice (`_rxFrame`, `_txFrame`), not on any stack. Payloads are locals in many places (128 bytes each). A new message larger than `VescStatus` grows every one of them.

## Flow cap on power phases (maxa4turbo.18)

**Why.** A power phase sends the pump a power and nothing else, so it does not follow the puck. Shots 568 / 569 (old beans, puck resistance 1.5 → 2.4) ran the *D-Flow (dark) power decline* profile at 1.8 → 1.0 ml/s. Shot 570 (new beans, resistance about 1.0) ran the same powers at 2.4–2.6 ml/s and was over in 26 s. A power phase can now carry a flow ceiling.

**In the profile.** `"maxFlow": <ml/s>` on a phase whose `pump` is the plain number (a power phase), next to `pump`:

```json
{ "name": "Decline power 66 to 60", "pump": 60, "maxFlow": 2.0, "transition": { "type": "linear", "target": "time", "duration": 25, "adaptive": false }, … }
```

`0` or no `maxFlow` = no cap, and such a phase is saved exactly as before (the field is only written when it is above 0). In the web UI: profile editor → the phase → *Pump Mode: Power* → **Maximum Flow (0 = No Limit)**, in ml/s, next to *Pump Power*. `schema/profile.json` has the field (and now also the ramp's `target`, which the firmware has written into every profile for a while and the schema did not know).

**What the pump does.** The power ramp runs as it always did: it starts from the previous power phase's power and follows the phase's transition. The cap only limits it:

- While the meter reads less than `maxFlow`, the pump gets the ramp power, to the bit, and the cap keeps no state. Nothing can wind up, and a step of the ramp reaches the pump in the same control cycle.
- In the control cycle (60 per second) in which the meter reads more than `maxFlow`, the flow PI of the measured-flow loop takes the pump. Its integral is set so that its first output is the power the pump already runs at, so there is no step. From there: `out = kp·(maxFlow − flow) + integral`, `integral += ki·(maxFlow − flow)·dt`, and the pump gets `min(ramp power, out)`.
- When `out` is back at the ramp power, the ramp runs the pump again: either the flow has dropped under the cap and the loop has brought the power back up, or the ramp has come down to what the loop was giving. The two are equal at that moment, so no step in that direction either.
- A power phase that begins with the flow already over its cap starts the loop from the power that is running, not from the ramp power: the pump does not step up first.
- The loop never stops the pump. Its lowest output is the pump's slowest speed (the meter page's *dead zone %*), and its integral stops going down there.

It is the flow loop of a flow phase with the same `kp`, `ki`, *dead zone %* (and low-power band) from the meter page, working in the same units. It uses the meter's reading only: no pump model, no coefficients, and `ff` is not used here (test: two runs with different coefficients and `ff` 0 / 1 give the same pump power in every cycle). Flow phases and pressure phases are not touched: the pump code of maxa4turbo.17 and this one were run side by side on the PC through 6,960 control cycles of flow, pressure and uncapped power phases and their changes, and gave the same power and pressure in every cycle.

**What to expect with the gains in use** (kp 0.025, ki 0.075, dead zone 10 %). From shots 567–570 (302 steady samples, CAN speed control): pump flow ≈ 0.265 ml/s per % of power − 0.79 ml/s per bar − 9.1, good to 0.06 ml/s between 55 and 67 % and 5.9 and 9 bar. On that pump and shot 570's puck, in the simulation: the step from the rise's power to 66 % still makes its flow peak; the cap takes over within 0.1 s, has the flow at 2.1–2.2 ml/s after 1 s and at 2.05 after about 10 s, with the power going 66 → 60 → 54 %. With the puck's resistance staying at 1.0 the pressure then ends near 4 bar instead of 6.6: resistance = √bar / flow, so 2.0 ml/s through that puck is (1.0 × 2.0)² = 4 bar. That is a model, not a measurement. The loop is slow on purpose: these gains kept it steady on every pump lag (0.05–0.4 s), system stiffness and delay tried, 150 ms of extra delay and meter noise included; twice the gains hunted with that extra delay on a fast pump. Raising `ki` makes the cap faster and also changes the flow phases.

**Between display and Pro.** The cap travels in the flow field of the power command (`PumpControl.flow`, 0 in stock and for phases without a cap). The Pro reports in its sensor data (`SensorData.flow_cap`, field 50) the cap while it holds the pump, and for half a second after, else 0. Protocol version stays 16. A Pro on maxa4turbo.17 ignores the cap; a display on maxa4turbo.16 never sends one. Largest message is still `VescStatus`, so no stack grows (see *Bluetooth host task stack*).

**Where it shows.**

- GaggiMate shot history, Shot Analyzer, the live chart and the dashboard's flow target: *target flow* (`tf`) is `maxFlow` while the cap holds the pump and 0 while the pump follows the ramp. *Pump power* (`pp`) is what the pump gets, as before, so under the cap it runs below the ramp. The shot file format is unchanged.
- `$D` to the meter board in a power phase with a cap: `pro_mode` 0, `target_ml_s` = the cap, and while it holds `ctrl_ml_s` = the cap, `i_pct` = the loop's integral and `pro_flags` bit 32. The meter board needs no update.
- Pro USB console, `S`: `Flow cap (power phase): 2.00 ml/s (holding), power asked 64.3%, power sent 57.1%`.
- New flow-loop settings from the meter page wait until the cap is out of use, as they wait for a flow phase to end.

**maxa4turbo.18 never capped on the machine (fixed in maxa4turbo.19).** Shots 572 / 573 (both boards on .18, `maxFlow` 2 on both power phases): the meter read 3.2–3.7 ml/s right after the step to 66 % and 2.7–3.1 for the rest of the pour, pump power stayed exactly on the ramp, target flow stayed 0. Cause: `DimmedPump::setPower(power, maxFlow)` fell back to the plain power command whenever the driver's mains output is in on / off mode (`setBinaryMode(true)`), and `setupVescCan()` (like the adapter before it) always sets that mode: the BLDC pump takes its speed from the driver's power value, the mains output is only on or off. So the cap never reached the pump on this machine. The tests did not show it because their pump driver was left in the dimmed mode, which this machine never runs, and one test even asked for the fallback. maxa4turbo.19 removes the check; the test rig now sets the driver up call for call as `GaggiMateController` does in this build (meter link, low-power band, the meter board's gains, `setBinaryMode(true)`), and `test_can_drive_takes_the_cap`, `test_mains_output_mode_does_not_change_the_pump_power` and `test_shot_573_is_held_at_the_cap` cover it. The display is not changed.

**Seeing what the cap did, on the machine.** The meter board's shot log has it 10 times a second, from the Pro's `$D`. Flow meter page → *Shot logs* → tick **Save shot logs to flash** before the shot, then download the newest log. In the rows of a power phase (`pro_mode` 0):

| column | no cap in the phase | cap set, pump on the ramp | cap holding the pump |
|---|---|---|---|
| `target_ml_s` | 0 | the cap | the cap |
| `ctrl_ml_s` | 0 | 0 | the cap |
| `pro_flags` bit 32 | off | off | on |
| `i_pct` | 0 | 0 | the loop's integral |
| `pump_pct` | the ramp power | the ramp power | under the ramp power |

`target_ml_s` 0 through a power phase whose profile has a cap means the cap did not reach the pump driver (what maxa4turbo.18 did). With the switch off the last shot is still in the board's memory: `http://flowmeter.local/shot` gives its rows as `[t_ms, flow, pulses, cup_g, pump_pct, bar, mode, target_bar, target_ml_s]`.

**Tests.** `pio test -e native -f test_power_flow_cap -f test_pump_power_cap`: the cap logic in `PressureController` and the real `DimmedPump.cpp`, against the pump and pucks of shots 567–570 and 572 / 573. The display side ran in the simulator (`pio run -e display-sim`; its mock controller knows the cap): profile save and reload, the editor field, the command, `tf` / `pp` in the live status and in the shot file. None of this is the machine: the check that counts is the meter board's log of a real shot (above).

## Screen rotation (maxa4turbo.20)

For a display board that is mounted turned. Web UI: Settings → General → Display Settings → **Screen Rotation**:

| Option | Board turned clockwise by | Stored (`screenRotation`, NVS `scr_rot`) |
|---|---|---|
| As built (USB port on the left) | 0° | 0 |
| USB port at the bottom | 270° (90° counter-clockwise) | 3 |
| USB port on the right | 180° | 2 |
| USB port on top | 90° | 1 |

The port positions are those of the Waveshare ESP32-S3-Touch-AMOLED-1.75: with stock GaggiMate its picture is upright with the USB-C plug at 9 o'clock (the video of this machine of Nov 24 2026 shows it; the maker's product picture has the port on the other side of the picture and is not what the board does). It takes effect with the next frame after *Save*, without a restart, and the start screen of the next boot is already turned. Default 0: a display flashed with this build shows the same picture as before until the option is changed.

**How.** The CO5300 panel can mirror its picture but not turn it a quarter (the display library says so in `Arduino_CO5300::setRotation`), so the frame is turned in software. LVGL and all screens stay as they are and keep drawing an upright 466 × 466 frame. `Amoled_DisplayPanel::pushColors()` sends that frame to the panel in panel order: same full-frame window, same number of pixels as without rotation, built 16 rows at a time in internal RAM (14.9 KB, fewer rows if that is not free) and sent strip after strip; each strip continues the memory write where the last one stopped. Touch points are turned back with the same mapping (`screen_rotation::touchToLogical`). The maths is in `src/display/drivers/common/ScreenRotation.h` with no Arduino or LVGL in it.

LVGL runs this panel in direct mode and calls the flush once per changed area, each time with the whole frame. With rotation on, the frame goes to the panel once per refresh, at the last of those calls (`Display::pushesOncePerRefresh()`), when every area is drawn into it. With rotation off (option 0) the flush is what it was.

Round AMOLED displays only (`AmoledDisplayDriver`); the other panel drivers ignore the setting.

**Checked on the host**, not on a board: `pio test -e native -f test_screen_rotation` (9 tests). They model the mount instead of repeating the formulas: a board turned one quarter clockwise shows panel pixel (px, py) at (n − 1 − py, px); for every option and every one of the 217,156 pixels the viewer has to see the upright frame, each pixel exactly once, and a finger on a point has to come back as that point. Web UI field, settings API and saving ran in the simulator (`pio run -e display-sim`: option chosen on the Settings page, *Save Settings*, read back from `/api/settings`, still there after a restart); its SDL panel does not turn. A standby-screen frame captured from the simulator was put through the board's strip code for each option and compared with the same frame turned by an image library: identical.

**Not checked: the picture on the panel.** The first look at the real display is the test. If the picture is cut, shifted or mixed up with an option other than *As built*, set it back to *As built* (the web UI does not depend on the screen) and report what it shows.

## Standby reaches the meter board (maxa4turbo.21)

The flow-meter board's screen dims after 5 minutes without activity and came back on whenever something moved the scale
by a gram, also while GaggiMate was in standby. The board could not know about standby: nothing on either link said
so, and the `heater_pct` field of `$D` is no sign of it (with the heater off the Pro leaves its last duty in that
field: 39.8 % was read on the machine hours into standby).

The Pro now adds the brew heater's setpoint as a 13th field of `$D` (`setpoint_c`). The display sets that setpoint to 0
in standby and in no other mode (`Controller::getTargetTemp()`), and the Pro clears it when the display is gone, so
`setpoint_c` 0 means "GaggiMate is in standby". Meter firmware v2.0.12 reads it: in standby its screen goes to sleep and
stays asleep (weight, flow and tare no longer wake it; the BOOT button and a setting changed on its web page still
do), and it comes on the moment GaggiMate leaves standby. A meter board on older firmware reads the first twelve
fields and ignores the new one; a Pro on older firmware sends twelve and the meter board behaves as before.

Nothing else in the controller changes: the same pump, heater and link code, one more number in a line that is sent
10 times per second. `test_line_protocol` covers the line (round trip, worst-case length against the meter board's
95-character receive buffer, the standby line).

## Web UI stalls: internal RAM (maxa4turbo.23), after a transmit-power try (maxa4turbo.22)

Display only. From Dec 14 2026 the web UI's shell loaded but larger transfers stalled: `endPacket(): could not send
data: 12` every 2 s, `Too many messages queued: closing connection`, the network watchdog reconnecting, while small
requests were answered.

**maxa4turbo.22** lowered the Wi-Fi transmit power to 8.5 dBm, because the flow-meter board in the same mount was heard
by no access point at 20 dBm and joined at once at 8.5 dBm (its own test, flow-scale-display-191 v2.0.16). On the
display it changed nothing: the log of Dec 16 shows the same stalls. **maxa4turbo.23** is back at upstream's 19.5 dBm
(`GM_WIFI_TX_POWER` in `src/display/core/Controller.cpp`).

What that log does show: with one browser connected the display ran for 100 s without a failed send and served the
86 KB shot-history index; each time a second WebSocket client connected, sends failed within a second or two and
stayed failed until the watchdog reconnected. Errno 12 is "no memory" for a frame on its way to the radio. The Wi-Fi
driver and every allocation under 4 KB (WebSocket messages, web responses) share the internal RAM, of which the display
had about 28-33 KB free on Dec 15 (largest piece 12-18 KB), and the screen-rotation strip of maxa4turbo.20 holds 14.9 KB
of it.

**maxa4turbo.23**:
- the rotation strip is 2 rows (1.9 KB) instead of 16 (14.9 KB): 13 KB of internal RAM back, at the same number of bus
  transfers per frame (the bus sends at most 1024 pixels at once; 2 rows are 932);
- the network watchdog prints, at warning level, internal RAM free / largest piece / lowest ever, PSRAM free, signal
  and transmit power: when Wi-Fi connects, at the first failed send, when sends work again, and when it declares
  "no egress".

**Measured with maxa4turbo.23 (Dec 16 2026):** internal RAM 53.8 KB free when Wi-Fi connects (largest piece 45 KB).
The shot-history index (86 KB) was requested three times within 2 s; 1.2 s after the first request the first send
failed with internal RAM at 11.1 KB free, largest piece 4.6 KB; when the watchdog gave up 12 s later it was 11.3 KB free,
largest piece 1.5 KB, lowest 4.9 KB. After the reconnect 52 KB were free again. Second time: 3 WebSocket clients and the
index twice, first failed send at 10.0 KB free, largest piece 3.1 KB, lowest 2.5 KB. Signal -44 dBm and 19.5 dBm
throughout. So the stalls are internal RAM running out while a large response is on its way, not the radio.

Where it goes: every frame waiting to be sent exists twice in internal RAM. lwIP keeps each TCP segment (about 1.5 KB,
below the 4 KB under which malloc() uses internal RAM) until it is acknowledged, up to 5.76 KB per connection; and
arduino-esp32 starts the Wi-Fi driver with *dynamic* send buffers, up to 32 of them, each taken from internal RAM when
a frame is handed over. ESP-IDF's own advice for boards with PSRAM is static send buffers.

**maxa4turbo.24** (both in `Controller::setupWifi()`):
- `WiFi.useStaticBuffers(true)`: the driver's buffers (8 send, 8 receive, 1.6 KB each) are made once at start. Costs
  about 19 KB of internal RAM for good, and the driver takes no more after that.
- `heap_caps_malloc_extmem_enable(1024)` (`GM_MALLOC_INTERNAL_BELOW`): malloc() uses internal RAM only below 1 KB, so
  the waiting TCP segments go to PSRAM. Upstream's WebSocket buffers already do this with a limit of 64 for the moment of
  their allocation (`PsramWsBuffer.h`); that helper now returns to the fork's limit instead of 4096.

Expected in the watchdog's lines: about 34 KB free at `[wifi connected]`, and no `[first failed send]` when the web UI
loads. Not yet run on the display.

## Not in this version (deliberately)

- **Alba on the meter board** (VL53L0X tank distance, PCA9634 lights, chime). The J4 controller build already forwards `$T` and `$L`; the meter side needs an I²C master + the bench check of the Alba's bus voltage from the plan. Until then: use the J5 build and leave the Alba on J4.
- **Scale board / J5 `$W`** — you're keeping the BOOKOO for now.
- **On-screen fault message** for a lost meter — display is stock.
- **PRESSURE phases with a flow limit** still use the stock model-based limit (your pressure tune is untouched). Say if you want the measured limit there too.

## Changes

- **maxa4turbo.33** (Dec 30 2026, controller only): a pressure phase no longer **gets stuck under its target**. The stock pressure loop integrates only within 30 % of the target; further away it is proportional and, with this machine's gains, settles where its power just carries the puck's flow. Shot 757 stood at 6.1 bar against 9 for 12 s at 61 % power (integral from 6.3 bar) and at 3.8 against 6 in the finish; 769 stood at 6.2-6.3 bar for 6 s. The integral now also works when the pressure stands still under that range (< 0.2 bar/s for 0.3 s) on a loaded puck: above 1.5 bar with less than 3 ml/s on the meter. Headspace fill (4-8 ml/s) is not touched, so nothing winds up there; without a live meter the loop is stock. `test_pressure_phase_does_not_stall` replays the Linea Micra profile on pucks from choked to coarse: the old loop stands at 6.0-6.3 / 3.7 bar, the new one is at 8.8 bar 14-15 s into the shot, highest 9.1 bar. Flow phases are unchanged. Not yet run on the machine.
- **maxa4turbo.32** (Dec 25 2026, display only): the display no longer crashes when a shot is started while the Bluetooth scale is still connecting. Core dump of Dec 25 (display .25, `LoadProhibited` at 0x10, task `DefaultUI::loop`): start on the brew screen -> `Controller::activate()` -> `BLEScalePlugin::onProcessStart()` -> `DecentScales::tare()` -> `writeValue()` on a null characteristic, while `loopTask` was still in `connect()` looking the characteristics up. The driver reports *connected* as soon as the link is up. The plugin now sends commands only after `connect()` has succeeded; a tare asked for before that is sent once the scale is ready (within 5 s, dropped when the shot ends), and a lock keeps the loop task from freeing the scale during a tare. Contains .26 (release valve choice, off by default). The *Task watchdog* reset of Dec 24 left no record and is not explained. The Pro stays on maxa4turbo.31, protocol unchanged. Not yet run on the machine.
- **maxa4turbo.31** (Dec 25 2026, controller only): the handover of .30 works on the machine's profile. Shot 742 (on .30): pump power still fell from 39 to 8 % at *Extraction Start*. The phase's target ramps from 1.8 bar (the skipped *Stabilize Saturate*) while the puck is at the 2 bar ceiling of *Start Saturate* (2.1-2.2 bar); .30 dropped the power taken over within 0.1 s when the pressure was 0.3 bar over the target. That limit is now 1 bar, so only a real step down in pressure ends the handover early. The .30 test started the target at 2.0 bar and missed it; `test_pressure_phase_target_starts_below_pressure` starts at 1.8 bar with 2.1-2.3 bar in the puck and fails with the old limit. Lowest power in it 31 %, no overshoot over 9.3 bar. Not yet run on the machine.
- **maxa4turbo.30** (Dec 24 2026, controller only): a pressure phase that follows a measured-flow phase **starts from the pump power that is running**. The pressure loop started without memory of it (integral 0), so near its target it asked for 0 %: shots 730 / 733 / 735 / 738 all dropped to 0 % at *Extraction Start*, pressure sagged from 2.2 to 2.0-2.1 bar and needed 1.5-2 s to come back. The power taken over is added to the loop's output and fades with a 3 s time constant (0.1 s once the pressure is 0.3 bar over the target). Simulated with the machine's gains and a pump and puck curve read from those shots (`test_pressure_phase_takes_over_running_power`): lowest power 0 -> 35 %, pressure after 2 s 2.4 -> 3.4 bar, overshoot of the target at most 0.3 bar from choked to coarse; a flow phase at high pressure followed by a lower target comes down as before. Applies to every profile that goes from a flow phase to a pressure phase; flow and power phases, and pressure phases after a power phase, are unchanged. Not yet run on the machine.
- **maxa4turbo.29** (Dec 24 2026, controller only): the pressure ceiling no longer holds the pump far below the ceiling. Shot 735 (on .28): the start hold worked (20 % when the water came, no spike), but *Fill Headspace* crept at 2.8–3.9 ml/s against 6 and took 8.3 s, because the ceiling PI had the pump at 0.5 bar under a 2 bar ceiling. Cause: both PIs rest on the applied power, so the one with the smaller proportional term wins; 3 ml/s short (`kp`·3 = 0.15) lost to 1.5 bar of room (`limKp`·1.5 = 0.045), and power rose only at `limKi`'s pace. Now the room beyond 0.7 bar under the ceiling counts 0.5 per bar on top; within 0.7 bar nothing changes. Replay with a pump curve read from shots 730 / 733 / 735 (`test_fill_reaches_target_shot_735`): 3.6 → 5.9 ml/s at 3 s, fill 7.3 → 5.0 s, pressure in *Start Saturate* peaks at 2.2 bar. Corrects the .28 entry: the hold alone did not cure the slow fill. Not yet run on the machine.
- **maxa4turbo.28** (Dec 24 2026, controller only): the start hold of .27 also comes on a shot that **starts on trapped pressure**. .27 checked "under 1 bar" once, at the moment the flow phase began; a shot that begins with several bar on the sensor (vented through the open valve within a few hundred ms) therefore never held. Shot 733: pump power 20 → 50 % in 0.75 s with no flow on the meter, the same climb as shot 730 before the fix. Now the hold waits and begins, from `start %`, when the pressure has come under 1 bar, as long as the meter has not shown water (`test_start_hold_after_trapped_pressure`: power when the water comes 37 → 22 %). Seen in shot 733 and **not changed**: when the water arrives the pressure ceiling PI takes the pump (50 → 26 %) at 0.5 bar under a 2 bar limit and then gives power back only at `limKi` pace (about 2 %/s), so *Fill Headspace* ran at 4.2–4.4 ml/s against 6 asked and took 6.5 s.
- **maxa4turbo.27** (Dec 23 2026, controller only): **start hold** in the measured-flow loop. Shot 730, *Fill Headspace* (6 ml/s): the meter read nothing for 1.75 s after the pump was switched on, the flow PI went from 20 to 99 % in that time and the flow came in at 10.7 ml/s. A flow phase that starts with the pump off, under 1 bar and with `ff 0` now lets the pump power rise by only 5 % of its range per second from `start %` until the meter reads 0.3 ml/s (or the pressure reaches 1 bar); the flow target's slew starts at that moment too. Then the PI runs as before, from the power that is running. Starts under pressure, flow phases that follow a running pump, pressure and power phases, the ceiling and the cutoff are unchanged. Simulated with shot 730's delay and the gains in use: power when the water comes 74 → 28 %, peak flow 14.9 → 6.0 ml/s (`test_start_hold_shot_730`). Not yet run on the machine.
- **maxa4turbo.26** (Dec 21 2026, display only): new choice for *Alt Relay / SSR2 Function*: **Pressure release valve (to drip tray)**. With it, the idle pressure release (meterlink.8: above 3 bar, 300 ms, at most once a minute, never during a shot, in steam mode or standby) switches SSR2 (gpio47) instead of the brew valve, so the water leaves through a second solenoid valve on the pump-to-boiler line and nothing comes out of the group. Default stays *Grind*: nothing changes until it is selected. The controller already switches SSR2 off on every error path.
- **maxa4turbo.25** (Dec 21 2026, display and controller): upstream nightly of Dec 21 merged (v1.10.0-22, `06c29cd8`; 11 commits since the fork's base of Nov 23): pairing a new controller from the waiting screen (GM-334), display uptime / reset reason / IP addresses in the web UI (#956), reconnect over a weak BLE link (GM-326), smart-dose tare without the process lock (GM-325), a crash fix in interrupt attach, theme cards and font (#1069), two UART-link fixes (#1094, #1098). One conflict, in `DefaultUI.cpp`: the fork's pump-stop label and upstream's waiting-for-controller state are both kept. The fork's own behaviour is unchanged.
- **maxa4turbo.24** (Dec 16 2026, display only): the web UI stalls were internal RAM running out while a large response was sent (measured with .23). The Wi-Fi driver gets fixed buffers at start and malloc() uses internal RAM only below 1 KB. The Pro stays on maxa4turbo.21, protocol unchanged. See *Web UI stalls*.
- **maxa4turbo.23** (Dec 16 2026, display only): the screen-rotation strip takes 1.9 KB of internal RAM instead of 14.9 KB; the network watchdog prints RAM, signal and transmit power when a send fails; transmit power back at 19.5 dBm. The Pro stays on maxa4turbo.21, protocol unchanged. See *Web UI stalls*.
- **maxa4turbo.22** (Dec 16 2026, display only): Wi-Fi transmit power 8.5 dBm instead of 19.5 dBm, as a test. No change on the display; taken back in .23.
- **maxa4turbo.21** (Dec 6 2026, controller only): the Pro tells the flow-meter board when GaggiMate is in standby, as a 13th field of `$D` (the brew heater's setpoint, 0 in standby). Meter firmware v2.0.12 keeps its screen asleep then and wakes it when GaggiMate wakes. Nothing else changes; the display stays on maxa4turbo.20, protocol unchanged. See *Standby reaches the meter board*.
- **maxa4turbo.20** (Dec 6 2026, display only): **screen rotation** for a display board that is mounted turned: Settings → General → Display Settings → *Screen Rotation* (As built with the USB port on the left / USB port at the bottom / on the right / on top). Picture and touch turn together, without a restart; default *As built*, so nothing changes until it is set. The frame is turned in software on its way to the panel (the CO5300 cannot turn a quarter), LVGL and the screens are untouched. Round AMOLED displays only. The Pro stays on maxa4turbo.19, protocol unchanged. See *Screen rotation*.
- **maxa4turbo.19** (Nov 28 2026, controller only): the flow cap of maxa4turbo.18 never took effect on this machine (shots 572 / 573 ran 2.7–3.7 ml/s against `maxFlow` 2 with the pump on the plain ramp). The Pro dropped the cap whenever the pump driver's mains output is in on / off mode, and the CAN drive (and the adapter) always run it in that mode. Check removed; nothing else in the pump code changes (maxa4turbo.17 and .19 give the same power and pressure in every cycle of flow, pressure and uncapped power phases, now compared in the machine's mode). The display stays on maxa4turbo.18. To see the cap on a shot: *Save shot logs to flash* on the flow meter page, then `target_ml_s`, `ctrl_ml_s` and `pro_flags` bit 32 in the log. See *Flow cap on power phases*.
- **maxa4turbo.18** (Nov 28 2026, Pro and display): **flow cap on power phases**. A power phase of a profile takes an optional `"maxFlow"` (ml/s; web UI: *Maximum Flow (0 = No Limit)* next to *Pump Power*). The pump follows the power ramp until the meter reads more than the cap; then the measured-flow loop holds the cap (power = the lower of the ramp and the loop), and hands back to the ramp when the flow has dropped under it. No step in either direction, nothing winds up, meter flow only. While the cap holds, the shot history and the live view show it as target flow (`tf`); pump power (`pp`) is logged as before. `0` or missing = no cap, same behaviour as maxa4turbo.17; flow and pressure phases unchanged. Protocol stays at version 16 (`SensorData.flow_cap`, field 50); flash the Pro and the display, the cap needs both. Meter and scale boards unchanged. See *Flow cap on power phases*.
- **maxa4turbo.17** (Nov 26 2026, controller only): fixes the reboot loop of maxa4turbo.16 (display stuck at *Waiting for controller*; `Stack canary watchpoint triggered (btController)` on the Pro's console right after every connect). NimBLE's host task ran out of its 4,096-byte stack while it acknowledged the display's first frame: `Endpoint::sendAck()` held a whole `Frame` as a local, and maxa4turbo.16 had made the `Frame` 72 bytes larger (708 → 780). `sendAck()` now writes its one field directly (same bytes on the link), and the host task has 8,192 bytes. New console line `Bluetooth stacks, most used so far: …` and the same figures in the `S` status. Pump drive and protocol unchanged; the display stays on maxa4turbo.16. See *Bluetooth host task stack*.
- **maxa4turbo.16** (Nov 26 2026): the CAN pump drive runs in **speed control**: `SET_RPM` instead of `SET_DUTY`, pump power × *Maximum Pump Power* × *Pump Speed at 100 %* (new setting, 67,000 ERPM = 58,400 × √(4.5 / 3.4)). Reason: on the Flipsky the open group reached 3.4 bar at 100 % (58,400 ERPM at 95 % duty) against 4.5 bar with the kit controller, and VESC firmware 7.00 runs field weakening in current and speed control only, not with duty commands. Under 1,000 ERPM asked the pump is released with `SET_CURRENT` 0 A (the VESC would short the phases there). Stall rule: 10,000 ERPM or more asked and under 200 ERPM measured for 500 ms. Pumps panel: *Target … RPM* in the header and a *Duty %* row per pump. Setting *Pump Speed Control (CAN)* off = duty control as in maxa4turbo.15. Protocol: `VescSettings` fields 3–4, `VescStatus` fields 9–11, protocol version unchanged (16); flash the Pro and the display. See *CAN pump drive* for the VESC Tool settings and what to re-check.
- **maxa4turbo.15** (Nov 26 2026): the fork's name changes from *meterlink* to *maxa4turbo* (see *Name* at the top); builds are `controller-maxa4turbo-j4`, `-j5`, `-j5-scale-j4`. CAN pump drive, see *CAN pump drive (maxa4turbo.15)*. The Pro drives the Flipsky dual VESC over CAN (TWAI on J6 GPIO13/12, 500 kbit/s) when the Velofuso adapter is not on J6, and keeps the analog output when it is. Pump stops for stall, motor temperature, VESC fault and a silent VESC; the display ends the shot and shows the reason on the standby screen. Web UI: dashboard panel *Pumps* and the settings *Second Pump (CAN)* and *Pump Motor Temperature Limit*. Protocol stays at version 16: two new messages (`VescSettings` 28, `VescStatus` 29), error codes 50–53 for pump stops with pump number and detail, add-on type 50. Flash Pro and display together. Nothing new upstream to merge (nightly still at `459b16f`); meter and scale boards unchanged.
- **meterlink.14** (Nov 23 2026): merged upstream nightly with mdwasp's *Minimum Pump Power* (Machine tab, 0..1, default 0 = off; GM-307): while a pressure or flow target is above zero the pump never drops below it, so a VESC/FOC drive keeps spinning instead of re-aligning mid-shot. In the fork the floor never overrides the latched 12.5 bar cutoff. It is a floor (max), not added to the fork's pump dead zone. Display and controller both need meterlink.14; meter and scale boards unchanged.
- **meterlink.13 + scale board v1.1.0** (Nov 19 2026): merged upstream nightly (70 commits: hardware settings, setup wizard, Smart Dose, PwmLight, LED effects, bonding switch, wired display link). The wired display link is off in the fork builds because Serial1 is the meter link on J5; the display stays on Bluetooth. Upstream no longer zeroes the hardware scale when a shot is saved (#985), so the Pro sends the scale board a new `$E,<id>` (pump-volume reset, no zeroing, 3× 100 ms apart) on every display tare; scale board v1.1.0 closes a finished shot on it. Flash scale board v1.1.0 together with meterlink.13 (v1.0.x still works, but a shot stays open until the 60 s tail).
- **meterlink.8** (Oct 28 2026, display only): idle pressure release through the brew valve, four settings on the Machine tab (on, 3 bar, 300 ms, 60 s). Controller stays at meterlink.7, meter at v1.7.7.
- **meterlink.7 + meter v1.7.6 / v1.7.7** (Oct 28 2026, review fixes): controller — flow phases without a ceiling get 10 bar; the 12.5 bar cutoff latches for the rest of the phase (`$D` flag 16; it arms only after the phase has seen the pressure below 12 bar, because the pressure builds to 12.5 bar during heat-up); the ceiling PI no longer takes the pump early after a re-arm under pressure (pre-load, 0.05 s tracking, 0.5 s lookahead); gains apply at the next flow phase and an empty `$G` field keeps the value in use; `$F` needs its sequence field; the manual power is re-asserted in the control task. Meter — a valve-followed log is written to flash a few rows per tick while the pump is off in its tail (the one-piece write at the end stalled the board, pulse interrupt included, into a shot started inside the tail), valve-followed logs are always saved, USB serial never blocks the loop (`setTxTimeoutMs(0)`), flow stays 0 after a stop until a new pulse (`micros()` wrap showed a phantom flow every 71.6 min), the web chart keeps the tail of logs with Pro columns, the BOOT reset respects the "also log flow" switch, flow to the Pro capped at 30 ml/s. v1.7.7: *Save shot logs to flash* switch, default off — a shot is still buffered for the page's chart, nothing is written, so no flash write can stall the pulse interrupt or the `$F` task; on for calibration runs and tests. Display unchanged (meterlink.6). Full review: `firmware-review-2026-10-28.md` in the package.
- **Meter v1.7.5** (Oct 27 2026): with the Pro connected, a GaggiMate shot log follows the brew valve: open while it is open, kept until 20 s after it closes (v1.7.4 cut the file 6 s after the last pulse). Pro and display unchanged (meterlink.6).
- **Pump model calibration v2** (Oct 27 2026, no firmware change): `profiles/cal2-*.json` and `scripts/fit_pump_model.py`, see *Pump model calibration v2*.
- **meterlink.6** (Oct 27 2026): Shot Analyzer draws pump power (chart line, legend toggle, compare mode, *Avg. Pump Power* in the analysis table; display). `$D` carries the brew heater output and the boiler temperature (controller), `LineProtocol` takes up to 14 fields per line. Meter board v1.7.4 logs them, and opens shot logs only for GaggiMate shots.
- **meterlink.5** (Oct 27 2026): display fork — pump power % in every GaggiMate shot (shot file field `pp`, Shot History chart line, JSON export). Controller unchanged from meterlink.4 apart from the version string.
- **meterlink.4** (Oct 27 2026): `$D` pump diagnostics to the meter board (logged by meter v1.7.3); with a dead zone set, a flow phase keeps the pump at its slowest speed instead of switching it off below the slowest flow. Dead zone 0 behaves as before. `LineProtocol` takes up to 11 fields per line.
- **meterlink.3** (Oct 27 2026): pump dead-zone setting for flow phases (8th `$G` field, console `G … [deadzone%]`). Default 0 = same behaviour as meterlink.2. Meter board v1.7.2 adds the field to its page.
- **meterlink.2** (Oct 27 2026): the pressure ceiling is an override PI instead of the target-trimming limiter plus bleed/cut backstop; slip-band guard; a flow phase starts from the duty already running. Fixes the 6.5 / 5.3 bar dips of shot 292. Meter board unchanged (v1.7.1).
- **meterlink.1** (Oct 25 2026): first release; Pro sends the `$H` heartbeat.

## Source

- `source/gaggimate-meterlink.patch`: the fork's commits against upstream `b78beee`. To get a working tree:
  `git clone https://github.com/jniebuhr/gaggimate.git && cd gaggimate && git checkout -b meterlink-flow-control b78beee && git am --keep-cr ../gaggimate-meterlink.patch && git tag v1.99.0-meterlink.8` (the controller images in the package were built at `v1.99.0-meterlink.7`, the display at `.8`)
  then `pio run -e controller-maxa4turbo-j5` (`controller-meterlink-j5` in that package), and for the display `scripts/build_webui.sh && pio run -e display` (the tag gives the build its version string; `--keep-cr` because upstream's PressureController.cpp has CRLF line ends); tests: `pio test -e native -f test_meter_flow_loop -f test_line_protocol`. Rebasing onto a newer nightly is `git rebase <nightly-commit>`; the change touches `PressureController`, `DimmedPump`, `GaggiMateController`, adds `MeterLink`/`LineProtocol` and two test suites.
- `meter/digmesa-flow-display.ino`: v1.7.7. `source/patch_v17.py` turned your v1.6.4 into v1.7.1, `source/patch_v172.py` v1.7.1 into v1.7.2, `source/patch_v173.py` v1.7.2 into v1.7.3, `source/patch_v174.py` v1.7.3 into v1.7.4, `source/patch_v175.py` v1.7.4 into v1.7.5, `source/patch_v176.py` v1.7.5 into v1.7.6, `source/patch_v177.py` v1.7.6 into v1.7.7 (every anchor asserted). Build settings unchanged: ESP32S3 Dev Module, 16 MB, `app3M_fat9M_16MB`, OPI PSRAM, CDC on boot, esp32 core 3.3.10, GFX Library for Arduino 1.6.4 (upstream 1.6.4 needs the three `spiFrequencyToClockDiv` calls patched for core 3.3.x — Waveshare's copy already has that), U8g2.
