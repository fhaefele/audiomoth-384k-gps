from __future__ import annotations

import errno
import itertools
import json
import subprocess
import sys
import tempfile
import unittest
import wave
from pathlib import Path
from unittest.mock import patch

import numpy as np

from sync import (
    CLOCK,
    RATE,
    TICKS,
    VALID,
    Anchor,
    Recording,
    Segment,
    align,
    good_intervals,
    measure,
    publish_output,
    simulate,
    write_fixture,
)

ROOT = Path(__file__).resolve().parents[1]
FREQUENCIES = (23_000, 101_000, 151_000)


def spectrum(path: Path, first_sample: int, samples: int) -> np.ndarray:
    with wave.open(str(path), "rb") as wav:
        if wav.getframerate() != RATE or wav.getnchannels() != 1:
            raise AssertionError("incorrect synchronized WAV format")
        wav.setpos(first_sample)
        data = np.frombuffer(wav.readframes(samples), dtype="<i2")
    amplitudes = np.fft.rfft(data)
    return amplitudes[np.asarray(FREQUENCIES) * samples // RATE]


class OfflineTests(unittest.TestCase):
    def setUp(self) -> None:
        self.workspace = tempfile.TemporaryDirectory()
        self.addCleanup(self.workspace.cleanup)
        self.root = Path(self.workspace.name)

    def test_c_wav_can_be_decoded_by_python_and_normal_pcm_reader(self) -> None:
        path = self.root / "c-fixture.WAV"
        subprocess.run(
            [ROOT / "build/test-timing", path], check=True, capture_output=True
        )
        segment = Segment.read(path)
        self.assertEqual(segment.device, 42)
        self.assertEqual(segment.first, 100)
        self.assertEqual(
            segment.anchors[0], Anchor(108 * TICKS + 48, 1800000000, VALID, 3)
        )
        self.assertEqual(segment.anchors[0].marker, 109)
        with wave.open(str(path), "rb") as reader:
            self.assertEqual(reader.getnframes(), 16)
            self.assertEqual(reader.getframerate(), RATE)
            reader.setpos(8)
            np.testing.assert_array_equal(
                np.frombuffer(reader.readframes(2), dtype="<i2"), [-19200, -19199]
            )
        np.testing.assert_array_equal(Recording([segment]).pcm(100, 116), -19200)

    def test_four_clocks_align_across_rollover_and_ultrasonic_band(self) -> None:
        source = simulate(self.root / "raw")
        destination = self.root / "aligned"
        report = align(source, destination)
        self.assertEqual(len(report), 4)
        self.assertTrue(all(len(item["files"]) == 1 for item in report))
        self.assertTrue(all(item["aligned_seconds"] == 4 for item in report))
        self.assertEqual(
            len({tuple(map(tuple, item["utc_grid_spans"])) for item in report}), 1
        )

        # The window straddles the devices' staggered WAV rollover around two seconds.
        count = RATE // 5
        bins = [
            spectrum(
                destination / item["files"][0]["file"], 2 * RATE - count // 2, count
            )
            for item in report
        ]
        for values in bins:
            expected = np.array([390, 300, 280]) * 16
            np.testing.assert_allclose(2 * np.abs(values) / count, expected, rtol=0.01)
        residuals = []
        for left, right in itertools.combinations(bins, 2):
            delays_us = (
                np.angle(left * right.conj())
                / (2 * np.pi * np.array(FREQUENCIES))
                * 1e6
            )
            residuals.extend(np.abs(delays_us))
        maximum = float(max(residuals))
        print(f"Four-clock simulation, maximum pairwise residual: {maximum:.3f} us")
        self.assertLess(maximum, 0.30)

    def test_missing_anchor_splits_output_instead_of_stretching(self) -> None:
        count = RATE * 6
        data = np.zeros(count, dtype="<i2")
        utc = 1800000000
        indices = [RATE // 10 + k * RATE for k in range(6)]
        for index in indices:
            data[index : index + 10] |= 1
        anchors = [
            Anchor(i * TICKS, utc + j, VALID, j + 1)
            for j, i in enumerate(indices)
            if j not in (2, 3)
        ]
        source = self.root / "gap.WAV"
        write_fixture(source, data, 0, anchors, 8, 1)
        intervals = good_intervals(Recording([Segment.read(source)]))
        self.assertEqual([interval.first.utc for interval in intervals], [utc, utc + 4])
        report = align([source], self.root / "aligned")
        self.assertEqual(len(report[0]["files"]), 2)
        self.assertEqual(report[0]["aligned_seconds"], 2)

    def bench_report(self, source: np.ndarray, shifts: list[int]) -> list[dict]:
        report = []
        for device, delay in enumerate(shifts):
            name = f"device-{device}.WAV"
            with wave.open(str(self.root / name), "wb") as writer:
                writer.setparams((1, 2, RATE, len(source), "NONE", "not compressed"))
                writer.writeframes(np.roll(source, delay).astype("<i2").tobytes())
            report.append(
                {
                    "device": device,
                    "rate_hz": RATE,
                    "files": [
                        {
                            "file": name,
                            "utc_second": 1800000000,
                            "offset_samples": 0,
                            "samples": len(source),
                        }
                    ],
                }
            )
        return report

    def test_bench_rejects_constant_and_periodic_signals(self) -> None:
        time = np.arange(4096) / RATE
        for source in (
            np.full(4096, 1200),
            5000 * np.sin(2 * np.pi * 48_000 * time),
            np.rint(30000 * np.sin(2 * np.pi * 1000 * time)),
        ):
            report = self.bench_report(source, [0, 2, -3, 5])
            for pair in measure(report, self.root, 1, 20_000, 160_000):
                self.assertEqual(pair["windows"], 0)
                self.assertEqual(pair["rejected_windows"], 1)
                self.assertIsNone(pair["median_delay_us"])

    def test_bench_rejects_competing_peaks_at_lag_limits(self) -> None:
        time = np.arange(4096) / RATE
        # Near 100 us the secondary peaks can round to bin 1228 or 1229.
        for fundamental in (10007, 10001, 10000):
            with self.subTest(fundamental=fundamental):
                phase = 2 * np.pi * fundamental * time
                source = 5000 * (np.sin(3 * phase) + np.sin(4 * phase))
                report = self.bench_report(source, [0] * 4)
                for pair in measure(report, self.root, 1, 20_000, 160_000):
                    self.assertEqual(pair["windows"], 0)
                    self.assertEqual(pair["rejected_windows"], 1)

    def test_bench_checks_inputs_against_report(self) -> None:
        report = self.bench_report(np.zeros(8192), [0] * 4)
        item = report[1]["files"][0]
        item["samples"] -= 1
        with self.assertRaisesRegex(ValueError, "length disagrees"):
            measure(report, self.root, 1, 20_000, 160_000)
        item["samples"] += 1
        item["file"] = report[0]["files"][0]["file"]
        with self.assertRaisesRegex(ValueError, "repeated WAV"):
            measure(report, self.root, 1, 20_000, 160_000)

    def test_bench_measures_nonzero_delays_for_all_six_pairs(self) -> None:
        source = np.random.default_rng(42).integers(-8000, 8000, RATE, dtype=np.int16)
        shifts = [0, 2, -3, 5]
        report = self.bench_report(source, shifts)
        result = measure(report, self.root, 3, 20_000, 160_000)
        self.assertEqual(len(result), 6)
        for pair in result:
            self.assertEqual(pair["windows"], 3)
            delay = shifts[pair["comparison"]] - shifts[pair["reference"]]
            self.assertAlmostEqual(
                pair["median_delay_us"], delay * 1e6 / RATE, delta=0.1
            )

    def test_bench_rejects_two_names_for_the_same_recording(self) -> None:
        report = self.bench_report(np.zeros(4096), [0] * 4)
        original = self.root / report[0]["files"][0]["file"]
        alias = self.root / "alias.WAV"
        if not original.stat().st_ino:
            self.skipTest("filesystem does not expose file identity")
        try:
            alias.hardlink_to(original)
        except OSError as error:
            self.skipTest(f"hard links unavailable: {error}")
        report[1]["files"][0]["file"] = alias.name
        with self.assertRaisesRegex(ValueError, "repeated WAV"):
            measure(report, self.root, 1, 20_000, 160_000)

    def test_bench_rejects_truncation_after_selected_window(self) -> None:
        source = np.random.default_rng(42).integers(
            -8000, 8000, 3 * 4096, dtype=np.int16
        )
        report = self.bench_report(source, [0] * 4)
        path = self.root / report[0]["files"][0]["file"]
        # One window selects the middle third. Keep that window and the
        # original header, but remove the last third of the PCM.
        path.write_bytes(path.read_bytes()[:-8192])
        with self.assertRaisesRegex(ValueError, "truncated bench WAV"):
            measure(report, self.root, 1, 20_000, 160_000)

    def test_bench_checks_files_without_selected_windows(self) -> None:
        report = self.bench_report(np.zeros(4096), [0] * 4)
        for entry in report:
            item = entry["files"][0]
            path = self.root / item["file"]
            second = self.root / f"part2-{path.name}"
            second.write_bytes(path.read_bytes())
            entry["files"].append(dict(item, file=second.name, offset_samples=4096))
        # A single measurement window will use the second part on all devices.
        first = self.root / report[0]["files"][0]["file"]
        first.write_bytes(first.read_bytes()[:-2])
        with self.assertRaisesRegex(ValueError, "truncated bench WAV"):
            measure(report, self.root, 1, 20_000, 160_000)

    def test_bad_marker_and_truncation_are_rejected(self) -> None:
        path = self.root / "bad.WAV"
        write_fixture(
            path,
            np.zeros(16, dtype="<i2"),
            0,
            [Anchor(125, 1800000000, VALID, 1)],
            3,
            1,
        )
        with self.assertRaisesRegex(ValueError, "missing PPS rising marker"):
            Segment.read(path)
        next_path = self.root / "truncated.WAV"
        next_path.write_bytes(path.read_bytes()[:-2])
        with self.assertRaisesRegex(ValueError, "invalid RIFF bounds"):
            Segment.read(next_path)

    def test_missing_file_is_detected(self) -> None:
        paths = simulate(self.root / "raw", 3)
        first = Segment.read(paths[0])
        last = Segment.read(paths[1])
        last.first += RATE
        with self.assertRaisesRegex(ValueError, "gapped input segments"):
            Recording([first, last])

    @unittest.skipUnless(sys.platform == "linux", "requires Linux FD limits")
    def test_many_wav_parts_under_a_low_file_descriptor_limit(self) -> None:
        paths = []
        for index in range(80):
            path = self.root / f"{index:03}.WAV"
            write_fixture(
                path, np.full(16, 2 * index, dtype="<i2"), index * 16, [], 3, 1
            )
            paths.append(path)
        subprocess.run(
            [
                sys.executable,
                "-c",
                """\
import resource
import sys
from pathlib import Path
from sync import Recording, Segment

resource.setrlimit(resource.RLIMIT_NOFILE, (64, 64))
recording = Recording([Segment.read(Path(path)) for path in sys.argv[1:]])
assert recording.pcm(15, 17).tolist() == [0, 2]
assert recording.pcm(1279, 1280).tolist() == [158]
""",
                *paths,
            ],
            cwd=ROOT,
            check=True,
            capture_output=True,
        )

    def test_utc_regression_across_wav_parts_is_rejected(self) -> None:
        paths = [self.root / name for name in ("first.WAV", "second.WAV")]
        for index, path in enumerate(paths):
            first = index * 16
            data = np.zeros(16, dtype="<i2")
            data[1] = 1
            write_fixture(
                path,
                data,
                first,
                [Anchor((first + 1) * TICKS, 1800000001 - index, VALID, index + 1)],
                3,
                1,
            )
        with self.assertRaisesRegex(ValueError, "nonmonotonic PPS across files"):
            Recording([Segment.read(path) for path in paths])

    def test_bracketing_marker_is_checked_in_the_adjacent_wav(self) -> None:
        anchor = Anchor(16 * TICKS, 1800000001, VALID, 1)
        first = np.zeros(16, dtype="<i2")
        second = np.zeros(16, dtype="<i2")
        for before, after in ((0, 0), (1, 1), (0, 1)):
            with self.subTest(before=before, after=after):
                first_path = self.root / f"{before}{after}-first.WAV"
                second_path = self.root / f"{before}{after}-second.WAV"
                first[-1], second[0] = before, after
                write_fixture(first_path, first, 0, [anchor], 3, 1)
                write_fixture(second_path, second, 16, [], 3, 1)
                parts = [Segment.read(first_path), Segment.read(second_path)]
                if after and not before:
                    self.assertEqual(Recording(parts).anchors, [anchor])
                else:
                    with self.assertRaisesRegex(
                        ValueError, "missing PPS rising marker"
                    ):
                        Recording(parts)

    def test_output_device_without_hardlinks_publishes_without_clobbering(self) -> None:
        path = self.root / "output.WAV"
        with (
            tempfile.TemporaryFile() as staging,
            patch("sync.os.link", side_effect=OSError(errno.ENOTSUP, "no hard links")),
        ):
            staging.write(b"test audio")
            publish_output(staging, path)
            self.assertEqual(path.read_bytes(), b"test audio")
            staging.seek(0)
            staging.write(b"other data")
            with self.assertRaises(FileExistsError):
                publish_output(staging, path)
            self.assertEqual(path.read_bytes(), b"test audio")

            path.unlink()
            with (
                patch("sync.shutil.copyfileobj", side_effect=OSError("disk full")),
                self.assertRaisesRegex(OSError, "disk full"),
            ):
                publish_output(staging, path)
            self.assertFalse(path.exists())

    def test_windows_exfat_hardlink_error_uses_copy_fallback(self) -> None:
        error = OSError(errno.EINVAL, "invalid function")
        error.winerror = 1
        path = self.root / "output.WAV"
        with (
            tempfile.TemporaryFile() as staging,
            patch("sync.os.link", side_effect=error),
        ):
            staging.write(b"test audio")
            publish_output(staging, path)
        self.assertEqual(path.read_bytes(), b"test audio")

    def test_inspect_cli_returns_machine_readable_timing(self) -> None:
        path = self.root / "cli.WAV"
        subprocess.run(
            [ROOT / "build/test-timing", path], check=True, capture_output=True
        )
        result = subprocess.run(
            [sys.executable, ROOT / "sync.py", "inspect", self.root],
            check=True,
            text=True,
            capture_output=True,
        )
        self.assertEqual(json.loads(result.stdout)[0]["anchors"][0]["utc"], 1800000000)

    def test_out_of_band_delay_is_not_inferred_without_good_pps(self) -> None:
        data = np.zeros(2 * RATE, dtype="<i2")
        source = self.root / "missing.WAV"
        write_fixture(source, data, 0, [], 3, 1)
        with self.assertRaisesRegex(
            ValueError, "no bracketing consecutive PPS anchors"
        ):
            align([source], self.root / "aligned")
        self.assertFalse((self.root / "aligned").exists())

    def test_excess_clock_error_is_not_treated_as_an_adjacent_second(self) -> None:
        data = np.zeros(2 * RATE, dtype="<i2")
        idx = RATE * 1002 // 1000
        data[0] = 1
        data[idx] = 1
        source = self.root / "rate.WAV"
        write_fixture(
            source,
            data,
            0,
            [
                Anchor(0, 1800000000, VALID, 1),
                Anchor(idx * TICKS, 1800000001, VALID, 2),
            ],
            3,
            1,
        )
        self.assertEqual(good_intervals(Recording([Segment.read(source)])), [])
        self.assertGreater(idx * TICKS - CLOCK, CLOCK // 1000)


if __name__ == "__main__":
    unittest.main()
