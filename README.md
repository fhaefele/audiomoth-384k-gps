# AudioMoth 384 kHz GPS recorder

Prototype firmware and offline alignment for four MicroMoths recording bat calls. A single GPS receiver distributes PPS and NMEA to all four units. Each recorder uses its own microphone, ADC clock, and SD card. The offline tool maps the recordings to a common 384 kHz UTC grid for time-difference-of-arrival analysis.

The prototype targets MicroMoth 1.0.1. Flashing, electrical fan-out, ADC capture, SD throughput, and pairwise timing on actual recorders are bench checks.

## Flash a bench unit

1. Sign in to GitHub and open [MicroMoth bench builds](https://github.com/fhaefele/audiomoth-384k-gps/actions/workflows/bench.yml). Choose a successful run for the commit you want, then download and unpack its **micromoth-bench** artifact. It contains the application-only `audiomoth-384k-gps.bin`, SHA-256 checksum, `COMMIT.txt`, `SETTINGS.TOML`, and license notices. Alternatively, [build locally](#build-and-run-software-tests). The archived [v0.1.0 prerelease](https://github.com/fhaefele/audiomoth-384k-gps/releases/tag/v0.1.0) predates the DMA and ADC cadence fixes. Use a current build for timing tests.
2. Connect one MicroMoth by USB in USB/OFF. In the [AudioMoth Flash App](https://www.openacousticdevices.info/flashing), choose **Use Local File**, select the binary, leave **Overwrite bootloader** unchecked, and flash. Power-cycle before using the firmware.
3. Put `SETTINGS.TOML` in the root of each microSD card. The supplied config runs for 20 seconds in 10-second WAV segments. It starts on the next PPS after verifying two consecutive UTC labels. Use the same future UTC start on all four cards for a scheduled run, with time for the GPS receiver to get a fix.
4. Connect the GPS signals below. Switch to CUSTOM or DEFAULT to arm. Red indicates recording, green indicates successful completion, and red at rest indicates an error. Read `STATUS.TXT` for the outcome and diagnostics. Keep the SD card installed until the recorder finishes. Power-cycle to run another session.
5. To restore a unit, connect it in USB/OFF and select **AudioMoth Firmware Basic** through the Flash App's standard-release tab. The [official manual](https://raw.githubusercontent.com/OpenAcousticDevices/Application-Notes/master/AudioMoth_Operation_Manual.pdf#page=30) describes both flash paths and recovery through manual bootloader entry.

## Shared GPS wiring

Use the [MicroMoth 1.0.1 datasheet, Figure 2 and §5.2](https://raw.githubusercontent.com/OpenAcousticDevices/Datasheets/main/MicroMoth_1_0_1_Datasheet/MicroMoth_1_0_1_Datasheet.pdf) to identify the pads.

| One GPS source | On each of the four MicroMoths |
| --- | --- |
| PPS output | `PA8` digital input |
| NMEA UART TX | `PB10` UART RX |
| Signal ground | GND |

Power the GPS independently. Use a common signal reference and a fan-out that meets the input limits of the **3 V MicroMoth GPIO**. Confirm levels and probe all four PPS inputs for skew. The prototype expects rising-edge PPS and one valid RMC message per second. The RMC message must begin after the PPS it labels. Confirm that relationship and the absolute UTC second with the specific receiver before using a UTC schedule.

## SD card settings

The parser accepts a flat subset of TOML with the keys in [SETTINGS.TOML](SETTINGS.TOML). A scheduled start uses an unquoted UTC offset date-time such as `2027-01-15T20:00:00Z`. The special value `"next_pps"` is useful for bring-up. The duration is 5–28,800 seconds, segmentation is 5–300 seconds, and gain can be `"low"`, `"low-medium"`, `"medium"`, `"medium-high"`, or `"high"`. The optional GPS UART baud rate defaults to 9600. PCM payload is 768 kB/s, or about 22 GB per eight-hour session per recorder.

## Inspect, align, and measure

Install [uv](https://docs.astral.sh/uv/) and run these commands from the checkout. Copy the completed WAV parts from all four units into one directory and preserve the originals.

```sh
uv run --locked sync.py inspect recordings > capture-report.json
uv run --locked sync.py align recordings --output aligned > utc-grid.json
uv run --locked sync.py measure utc-grid.json --input-dir aligned > pairwise-delays.json
```

The aligner groups parts by device and session and joins adjacent parts before interpolation so rollover does not interrupt the resampling window. It strips PPS from the audio, applies band-limited fractional-delay interpolation, and writes aligned PCM. The report gives each output's Unix UTC second and integer sample offset within that second. Use both fields when comparing arrival times. Each input segment is self-contained and a CSV is unnecessary. The tool reports flagged captures, missing file parts, and markers inconsistent with their metadata. It splits output around unusable PPS intervals and trims samples without valid bracketing anchors or interpolation support.

If NMEA stops, the recorder continues counting PPS edges to check UTC when messages resume. For each gap in PPS, the time since the last good pulse must fit only one whole-second count within the ±0.1% clock tolerance. If a long PPS outage leaves multiple possible UTC labels, the recorder keeps saving raw audio and withholds timing anchors for the rest of that session.

`measure` expects one aligned session per recorder and a common broadband signal. It reports signed median and absolute p95, p99, and max delay for all six pairs. It searches within ±100 µs and rejects windows with no signal, a weak or boundary peak, or a competing peak at least 95% as high. The selected band must contain at least 1% of the full spectrum's amplitude norm after removing DC and applying the window. Zero accepted windows means the delay is unknown. Use `--low-hz` and `--high-hz` to specify the bench signal's band. A narrow or periodic signal can create ambiguous correlation peaks.

## WAV timing format

Native files are mono little-endian PCM16 at 384 kHz. A signed 12-bit ADC reading is scaled by 16 into bits 15–4. Bit 0 carries the digital PPS level. Firmware reconstructs the level from hardware-captured digital transitions and carries it across DMA blocks and files. Clearing bit 0 recovers the exact scaled ADC word. Run extraction on the originals, since editing and format conversion can discard the PPS bit or the timing chunk.

The RIFF chunk `mpps` follows the PCM and contains these little-endian fields:

| Record | Fields in order |
| --- | --- |
| Header (40 bytes) | Version `u32`, nominal timer Hz `u32`, device ID `u64`, session ID `u64`, first stream sample `u64`, capture flags `u32`, anchor count `u32` |
| PPS anchor (24 bytes) | Stream position in nominal timer ticks `i64`, Unix UTC second `u64`, validity flags `u32`, local PPS sequence `u32` |

Version 1 uses 125 nominal 48 MHz ticks per audio sample. A rising edge at tick position `p` has its marker at stream sample `ceil(p/125)`. TIMER2 triggers the ADC and a synchronous PRS start also starts TIMER3. TIMER3 captures the PPS edge at 6 MHz, giving 167 ns timestamp steps before analog, clock, and routing errors. The nominal ADC pipeline offset in code is a model to verify on the bench. Anchor flag 1 means the PPS has passed the live RMC sequence checks. An interrupted or failed write can leave a `.PART` file or a finalized WAV flagged incomplete.

## Build and run software tests

```sh
git clone --recurse-submodules https://github.com/fhaefele/audiomoth-384k-gps.git
cd audiomoth-384k-gps
make
make test
uv run --locked ruff check sync.py tests
```

Use [Arm GNU Embedded Toolchain 10.3-2021.10](https://developer.arm.com/downloads/-/gnu-rm) with `arm-none-eabi-*` on PATH, or pass `ARM_PREFIX=/path/to/bin/arm-none-eabi-` to `make`. The vendor submodule and linker script fix the SDK revision and application flash origin at `0x4000`. The build produces `build/audiomoth-384k-gps.bin` and an ELF and map for inspection. Host C checks require a C99 compiler. The Python lockfile pins the offline dependencies.

Run the simulation manually with:

```sh
uv run --locked sync.py simulate --output simulated
uv run --locked sync.py align simulated/*.WAV --output simulated-aligned > simulated-grid.json
```

The software tests simulate different phases and crystal errors on four units, check alignment across file rollover at 23, 101, and 151 kHz, and exercise bad timing records and data gaps. The host C test writes a firmware-format fixture that both the offline tool and a standard WAV reader open. The tests also check that the bench measurement recovers known nonzero delays. Hardware timing and capture reliability remain bench measurements.

## Four-MicroMoth bench test

1. Run the supplied 20-second settings on one wired unit. Check for two 384 kHz WAVs with 3,840,000 samples each and approximately one valid UTC anchor per second in `inspect`. In `STATUS.TXT`, check for zero capture flags and UART losses, 7,680,000 for both `samples_written` and `samples_bracketed`, and SD write latency and ring occupancy with headroom. The latter sample count covers PCM between consecutive validated UTC pulses before interpolation trims the ends. Gaps in GPS timing give a red LED at rest even if all PCM was saved. The ADC cadence check timestamps every 1,024 completed conversions against the sampling clock and reports its block count and first and last phase in 48 MHz ticks. Capture flag 32 indicates work was stopped because the two did not agree.
2. Repeat on four units with one GPS source. Probe the common PPS at each input and record its distribution skew. Feed a shared broadband electrical stimulus into an appropriate test fixture, or use a co-located acoustic source and account for path differences. Use an ultrasonic sweep or band-limited noise that covers the band needed for the bats.
3. Align, then run `measure`. Keep the raw captures, grid manifest, six-pair delay report, and source model and firmware versions with the results. Check for whole-sample and whole-second offsets as well as fractional residuals. The design target is about 1 µs pairwise.
4. Exercise rollover, GPS loss, a single disconnected branch, power cycling, and a sustained run with the intended SD cards. Verify that only supported intervals are produced after interrupted timing and that missing PCM is never time-compressed during alignment.

## Attribution and licenses

The prototype firmware and offline tools in this repository are released under the [MIT License](LICENSE).

The flash image builds against Open Acoustic Devices' **AudioMoth-Project** for board initialization, audio and DMA, SD access, USB, and the application linker layout. Open Acoustic Devices releases its software under MIT. This repository pins the upstream submodule and retains its copyright and license notices. [Open Acoustic Devices reuse policy](https://www.openacousticdevices.info/open-source) · [Pinned AudioMoth-Project](https://github.com/OpenAcousticDevices/AudioMoth-Project/tree/63d4e3646fa43a29b3c0e2b31ae24103c74b57bd)

The standard firmware's 384 kHz capture path and the GPS Sync firmware's PPS timing approach informed this design. [AudioMoth Firmware Basic](https://github.com/OpenAcousticDevices/AudioMoth-Firmware-Basic) · [AudioMoth GPS Sync](https://github.com/OpenAcousticDevices/AudioMoth-GPS-Sync)

The image also contains SDK and runtime code under separate terms, including Silicon Labs' legacy terms for the USB and microSD drivers, Arm startup and CMSIS notices, ChaN's FatFs notices, and the linked Arm GNU runtime notices. The bench bundle ships with [THIRD_PARTY_NOTICES.txt](THIRD_PARTY_NOTICES.txt) and the project license. [Silicon Labs EFM32 SDK licensing overview](https://community.silabs.com/s/article/software-licensing-for-efm32?language=en_US)

The design and bench acceptance criteria are tracked in [issue #1](https://github.com/fhaefele/audiomoth-384k-gps/issues/1).
