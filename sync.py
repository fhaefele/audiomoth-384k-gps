"""Inspect and synchronize native 384 kHz MicroMoth GPS WAVs."""

from __future__ import annotations

import argparse
import bisect
import errno
import itertools
import json
import math
import os
import shutil
import struct
import tempfile
import wave
from dataclasses import dataclass
from datetime import UTC, datetime
from pathlib import Path
from typing import BinaryIO

import numpy as np

RATE = 384_000
CLOCK = 48_000_000
TICKS = CLOCK // RATE
TIMING = struct.Struct("<IIQQQII")
ANCHOR = struct.Struct("<qQII")
VALID = 1
HALF_KERNEL = 48
PHASE_COUNT = 1024
OUTPUT_BLOCK = 4096
MAX_PART = 300 * RATE
MAX_TIMING_BYTES = 64 * 1024


@dataclass(frozen=True)
class Anchor:
    ticks: int
    utc: int
    flags: int
    sequence: int

    @property
    def marker(self) -> int:
        return -(-self.ticks // TICKS)


@dataclass
class Segment:
    path: Path
    device: int
    session: int
    first: int
    flags: int
    data_offset: int
    samples: int
    anchors: tuple[Anchor, ...]

    @property
    def end(self) -> int:
        return self.first + self.samples

    @classmethod
    def read(cls, path: Path) -> Segment:
        chunks = {}
        with path.open("rb") as file:
            header = file.read(12)
            if len(header) != 12:
                raise ValueError(f"{path}: truncated RIFF header")
            riff, size, kind = struct.unpack("<4sI4s", header)
            limit = size + 8
            if riff != b"RIFF" or kind != b"WAVE" or limit != path.stat().st_size:
                raise ValueError(f"{path}: invalid RIFF bounds")
            while file.tell() < limit:
                chunk = file.read(8)
                if len(chunk) != 8:
                    raise ValueError(f"{path}: short chunk header")
                tag, size = struct.unpack("<4sI", chunk)
                offset = file.tell()
                end = offset + size + size % 2
                if end > limit:
                    raise ValueError(f"{path}: chunk extends past RIFF")
                if tag in (b"fmt ", b"data", b"mpps"):
                    if tag in chunks:
                        raise ValueError(f"{path}: duplicate {tag!r} chunk")
                    chunks[tag] = (offset, size)
                file.seek(end)
            if any(tag not in chunks for tag in (b"fmt ", b"data", b"mpps")):
                raise ValueError(f"{path}: expected fmt, data, and mpps chunks")
            fmt_at, fmt_size = chunks[b"fmt "]
            data_at, data_size = chunks[b"data"]
            file.seek(fmt_at)
            if (
                fmt_size < 16
                or fmt_at > data_at
                or struct.unpack("<HHIIHH", file.read(16))
                != (1, 1, RATE, RATE * 2, 2, 16)
            ):
                raise ValueError(f"{path}: expected 384 kHz mono PCM16")
            if not data_size or data_size % 2:
                raise ValueError(f"{path}: empty or incomplete audio data")
            timing_at, timing_size = chunks[b"mpps"]
            if not TIMING.size <= timing_size <= MAX_TIMING_BYTES:
                raise ValueError(f"{path}: invalid timing chunk size")
            file.seek(timing_at)
            version, clock, device, session, first, flags, count = TIMING.unpack(
                file.read(TIMING.size)
            )
            if (
                version != 1
                or clock != CLOCK
                or TIMING.size + count * ANCHOR.size != timing_size
            ):
                raise ValueError(f"{path}: unsupported timing chunk")
            anchors = tuple(
                Anchor(*ANCHOR.unpack(file.read(ANCHOR.size))) for _ in range(count)
            )

            segment = cls(
                path, device, session, first, flags, data_at, data_size // 2, anchors
            )
            segment.validate(file)
            return segment

    def read_samples(self, file: BinaryIO, first: int, count: int) -> np.ndarray:
        file.seek(self.data_offset + first * 2)
        data = file.read(count * 2)
        if len(data) != count * 2:
            raise ValueError(f"{self.path}: truncated PCM data")
        return np.frombuffer(data, dtype="<i2")

    def validate_marker(
        self, file: BinaryIO, sample: int, previous_high: bool = False
    ) -> None:
        first = max(0, sample - 1)
        words = self.read_samples(file, first, sample + 1 - first)
        if sample:
            previous_high = bool(words[0] & 1)
        if not words[-1] & 1 or previous_high:
            raise ValueError(
                f"{self.path}: missing PPS rising marker at sample {sample}"
            )

    def validate(self, file: BinaryIO) -> None:
        for index, anchor in enumerate(self.anchors):
            if anchor.flags != VALID:
                raise ValueError(f"{self.path}: unknown or invalid anchor flags")
            if index:
                previous = self.anchors[index - 1]
                if not (
                    previous.ticks < anchor.ticks
                    and previous.utc < anchor.utc
                    and previous.sequence < anchor.sequence
                ):
                    raise ValueError(f"{self.path}: nonmonotonic PPS anchors")
            sample = anchor.marker - self.first
            if 0 <= sample < self.samples:
                self.validate_marker(file, sample)


@dataclass
class Recording:
    parts: list[Segment]

    def __post_init__(self) -> None:
        self.parts.sort(key=lambda part: part.first)
        self.starts = [part.first for part in self.parts]
        self.first = self.parts[0].first
        self.end = self.parts[-1].end
        self.device = self.parts[0].device
        self.session = self.parts[0].session
        by_sequence: dict[int, Anchor] = {}
        checked_markers = set()
        for index, part in enumerate(self.parts):
            if part.flags:
                raise ValueError(f"{part.path}: firmware flagged incomplete capture")
            if index and self.parts[index - 1].end != part.first:
                raise ValueError(f"{part.path}: overlapping or gapped input segments")
            for anchor in part.anchors:
                existing = by_sequence.setdefault(anchor.sequence, anchor)
                if existing != anchor:
                    raise ValueError(
                        f"{part.path}: inconsistent PPS near file boundary"
                    )
                if part.first < anchor.marker < part.end:
                    checked_markers.add(anchor.sequence)
        self.anchors = sorted(by_sequence.values(), key=lambda anchor: anchor.ticks)
        for earlier, later in itertools.pairwise(self.anchors):
            if not (
                earlier.ticks < later.ticks
                and earlier.utc < later.utc
                and earlier.sequence < later.sequence
            ):
                raise ValueError(f"{self.parts[0].path}: nonmonotonic PPS across files")

        for anchor in self.anchors:
            marker = anchor.marker
            if (
                anchor.sequence in checked_markers
                or not self.first <= marker < self.end
            ):
                continue
            index = bisect.bisect_right(self.starts, marker) - 1
            part = self.parts[index]
            sample = marker - part.first
            previous_high = False
            if not sample and index:
                previous = self.parts[index - 1]
                with previous.path.open("rb") as file:
                    previous_high = bool(
                        previous.read_samples(file, previous.samples - 1, 1)[0] & 1
                    )
            with part.path.open("rb") as file:
                part.validate_marker(file, sample, previous_high)

    def pcm(self, start: int, stop: int) -> np.ndarray:
        if not self.first <= start <= stop <= self.end:
            raise ValueError("requested audio outside recording")
        if start == stop:
            return np.empty(0, dtype="<i2")
        index = bisect.bisect_right(self.starts, start) - 1
        pieces = []
        while start < stop:
            part = self.parts[index]
            stop_here = min(stop, part.end)
            with part.path.open("rb") as file:
                pieces.append(
                    part.read_samples(file, start - part.first, stop_here - start)
                )
            start = stop_here
            index += 1
        words = pieces[0] if len(pieces) == 1 else np.concatenate(pieces)
        return np.bitwise_and(words, np.int16(-2))


@dataclass(frozen=True)
class Interval:
    first: Anchor
    stop: Anchor
    start_grid: int
    stop_grid: int


def good_intervals(recording: Recording) -> list[Interval]:
    intervals = []
    for first, stop in itertools.pairwise(recording.anchors):
        seconds = stop.utc - first.utc
        elapsed = stop.ticks - first.ticks
        if (
            seconds != 1
            or stop.sequence - first.sequence != 1
            or abs(elapsed - CLOCK) > CLOCK // 1000
        ):
            continue
        # Both endpoints of the sinc stencil must fall inside actual PCM.
        min_ticks = (recording.first + HALF_KERNEL) * TICKS
        max_ticks = (recording.end - HALF_KERNEL - 1) * TICKS
        min_offset = max(0, -(-(min_ticks - first.ticks) * RATE // elapsed))
        max_offset = min(RATE, (max_ticks - first.ticks) * RATE // elapsed + 1)
        if min_offset < max_offset:
            start_grid = first.utc * RATE + min_offset
            stop_grid = first.utc * RATE + max_offset
            intervals.append(Interval(first, stop, start_grid, stop_grid))
    return intervals


def sinc_table() -> tuple[np.ndarray, np.ndarray]:
    offset = np.arange(-HALF_KERNEL + 1, HALF_KERNEL + 1)
    fractions = np.arange(PHASE_COUNT + 1)[:, None] / PHASE_COUNT
    dx = offset - fractions
    cutoff = 0.96
    beta = 8.6
    window = np.i0(beta * np.sqrt(np.maximum(0, 1 - (dx / HALF_KERNEL) ** 2))) / np.i0(
        beta
    )
    weights = np.sinc(cutoff * dx) * window
    return offset, (weights / weights.sum(axis=1, keepdims=True)).astype(np.float32)


def interpolate(
    recording: Recording,
    interval: Interval,
    start: int,
    stop: int,
    offsets: np.ndarray,
    table: np.ndarray,
) -> np.ndarray:
    delta = np.arange(
        start - interval.first.utc * RATE, stop - interval.first.utc * RATE
    )
    # Subtract the integer source origin before using floats. UTC remains integer.
    origin, phase = divmod(interval.first.ticks, TICKS)
    positions = phase / TICKS + delta * (
        (interval.stop.ticks - interval.first.ticks) / CLOCK
    )
    floor = np.floor(positions).astype(np.int64)
    phases = np.rint((positions - floor) * PHASE_COUNT).astype(np.intp)
    centers = floor + origin
    start_source = int(centers[0] + offsets[0])
    stop_source = int(centers[-1] + offsets[-1] + 1)
    pcm = recording.pcm(start_source, stop_source)
    samples = pcm[centers[:, None] - start_source + offsets]
    values = np.einsum("ij,ij->i", samples, table[phases], dtype=np.float32)
    return np.clip(np.rint(values), -32768, 32767).astype("<i2")


def covered(intervals: list[Interval]) -> list[tuple[int, int]]:
    spans: list[tuple[int, int]] = []
    for interval in intervals:
        if spans and interval.start_grid == spans[-1][1]:
            spans[-1] = (spans[-1][0], interval.stop_grid)
        else:
            spans.append((interval.start_grid, interval.stop_grid))
    return spans


def publish_output(temporary: BinaryIO, path: Path) -> None:
    temporary.flush()
    try:
        os.link(temporary.name, path)
        return
    except OSError as error:
        # Windows can map ERROR_INVALID_FUNCTION to EINVAL on exFAT.
        unsupported = error.errno in (errno.EPERM, errno.ENOSYS, errno.ENOTSUP)
        if not unsupported and getattr(error, "winerror", None) not in (1, 50):
            raise

    # FAT and exFAT lack hard links. Reserve the destination exclusively.
    temporary.seek(0)
    target = path.open("xb")
    try:
        with target:
            shutil.copyfileobj(temporary, target)
    except BaseException:
        path.unlink()
        raise


def write_output(
    path: Path,
    recording: Recording,
    intervals: list[Interval],
    first: int,
    end: int,
    offsets: np.ndarray,
    table: np.ndarray,
) -> None:
    with tempfile.NamedTemporaryFile(dir=path.parent, suffix=".part") as temporary:
        with wave.open(temporary, "wb") as file:
            file.setparams((1, 2, RATE, end - first, "NONE", "not compressed"))
            cursor = first
            for interval in intervals:
                start = max(first, interval.start_grid)
                stop = min(end, interval.stop_grid)
                if start >= stop:
                    continue
                if cursor != start:
                    raise ValueError("unexpected UTC gap in output")
                for block in range(start, stop, OUTPUT_BLOCK):
                    samples = interpolate(
                        recording,
                        interval,
                        block,
                        min(stop, block + OUTPUT_BLOCK),
                        offsets,
                        table,
                    )
                    file.writeframesraw(samples.tobytes())
                cursor = stop
            if cursor != end:
                raise ValueError("incomplete synchronized output")
        publish_output(temporary, path)


def inspect(path: Path) -> dict:
    item = Segment.read(path)
    return {
        "path": str(path),
        "device": f"{item.device:016X}",
        "session": f"{item.session:016X}",
        "rate_hz": RATE,
        "samples": item.samples,
        "first_sample": item.first,
        "capture_flags": item.flags,
        "anchors": [vars(anchor) for anchor in item.anchors],
    }


def align(paths: list[Path], destination: Path) -> list[dict]:
    groups: dict[tuple[int, int], list[Segment]] = {}
    for path in paths:
        segment = Segment.read(path)
        groups.setdefault((segment.device, segment.session), []).append(segment)

    all_jobs = []
    for group in groups.values():
        recording = Recording(group)
        intervals = good_intervals(recording)
        spans = covered(intervals)
        if not spans:
            raise ValueError(f"{group[0].path}: no bracketing consecutive PPS anchors")
        all_jobs.append((recording, intervals, spans))

    destination.mkdir(parents=True, exist_ok=True)
    offsets, table = sinc_table()
    report = []
    for recording, intervals, spans in all_jobs:
        files = []
        for start, stop in spans:
            for first in range(start, stop, MAX_PART):
                end = min(first + MAX_PART, stop)
                utc, subsample = divmod(first, RATE)
                stamp = datetime.fromtimestamp(utc, UTC).strftime("%Y%m%d_%H%M%S")
                name = f"{recording.device:016X}_{recording.session:016X}_{stamp}_{subsample:06}_SYNC.WAV"
                path = destination / name
                write_output(path, recording, intervals, first, end, offsets, table)
                files.append(
                    {
                        "file": name,
                        "utc_second": utc,
                        "offset_samples": subsample,
                        "samples": end - first,
                    }
                )
        report.append(
            {
                "device": f"{recording.device:016X}",
                "session": f"{recording.session:016X}",
                "rate_hz": RATE,
                "utc_grid_spans": spans,
                "input_seconds": (recording.end - recording.first) / RATE,
                "aligned_seconds": sum(stop - start for start, stop in spans) / RATE,
                "files": files,
            }
        )
    return report


def write_fixture(
    path: Path,
    data: np.ndarray,
    first: int,
    anchors: list[Anchor],
    device: int,
    session: int,
) -> None:
    """Write a synthetic input using the firmware's version-one timing structure."""
    body = TIMING.pack(1, CLOCK, device, session, first, 0, len(anchors)) + b"".join(
        ANCHOR.pack(anchor.ticks, anchor.utc, anchor.flags, anchor.sequence)
        for anchor in anchors
    )
    header = struct.pack(
        "<4sI4s4sIHHIIHH4sI",
        b"RIFF",
        36 + data.nbytes + 8 + len(body),
        b"WAVE",
        b"fmt ",
        16,
        1,
        1,
        RATE,
        RATE * 2,
        2,
        16,
        b"data",
        data.nbytes,
    )
    with path.open("xb") as file:
        file.write(header)
        file.write(data.astype("<i2", copy=False).tobytes())
        file.write(struct.pack("<4sI", b"mpps", len(body)))
        file.write(body)


def simulate(destination: Path, seconds: int = 4) -> list[Path]:
    """Generate four clocks with different ppm and phase observing the same signal."""
    if not 3 <= seconds <= 30:
        raise ValueError("simulation duration must be 3 to 30 seconds")
    destination.mkdir(parents=True, exist_ok=True)
    epoch = 1_798_934_400
    paths = []
    for device, (ppm, offset) in enumerate(
        ((36, 0.23), (-27, 0.72), (8, 0.48), (-13, 0.11)), 1
    ):
        rate = RATE * (1 + ppm * 1e-6)
        count = round((seconds + 0.01) * rate)
        time = (np.arange(count) - (0.004 * rate + offset)) / rate
        samples = (
            np.rint(
                390 * np.sin(2 * np.pi * 23_000 * time)
                + 300 * np.sin(2 * np.pi * 101_000 * time)
                + 280 * np.sin(2 * np.pi * 151_000 * time)
            ).astype(np.int16)
            * 16
        )
        anchors = []
        for second in range(seconds + 1):
            ticks = round(((second + 0.004) * rate + offset) * TICKS / 8) * 8
            anchor = Anchor(ticks, epoch + second, VALID, second + 1)
            anchors.append(anchor)
            samples[anchor.marker : anchor.marker + round(rate / 10)] |= 1
        cut = round(rate * seconds / 2) + 77
        for part, (first, end) in enumerate(((0, cut), (cut, count)), 1):
            # Include neighboring anchors on both sides of each data segment.
            left = max(0, bisect.bisect_right([a.marker for a in anchors], first) - 1)
            right = min(
                len(anchors), bisect.bisect_left([a.marker for a in anchors], end) + 1
            )
            path = destination / f"MICROMOTH_{device}_{part}.WAV"
            write_fixture(
                path, samples[first:end], first, anchors[left:right], device, 1
            )
            paths.append(path)
    return paths


def delay_us(
    x: np.ndarray, y: np.ndarray, fft_size: int, oversampling: int
) -> float | None:
    """Return a delay only for a strong, unambiguous correlation peak."""
    scale = np.linalg.norm(x) * np.linalg.norm(y)
    if not scale:
        return None
    # 100 us is 1228.8 steps at 32x. A competing peak just inside the
    # limit can round to bin 1229, which must participate in the search.
    max_lag = math.ceil(100e-6 * RATE * oversampling)
    correlation = np.fft.irfft(y * x.conj(), fft_size * oversampling)
    # Keep one neighbor outside each limit to test for peaks at both limits.
    padded = np.concatenate((correlation[-max_lag - 1 :], correlation[: max_lag + 2]))
    nearby = padded[1:-1]
    peak = int(np.argmax(nearby))
    coefficient = nearby[peak] * fft_size * oversampling / (2 * scale)
    if peak in (0, 2 * max_lag) or coefficient < 0.6:
        return None
    # A pure tone can have near-perfect correlation at many different lags.
    # Compare local maxima, not adjacent samples of the oversampled peak.
    maxima = (nearby > padded[:-2]) & (nearby >= padded[2:])
    if np.count_nonzero(maxima & (nearby >= 0.95 * nearby[peak])) != 1:
        return None
    return (peak - max_lag) * 1e6 / (RATE * oversampling)


def measure(
    report: list[dict], directory: Path, windows: int, low: int, high: int
) -> list[dict]:
    """Measure residual pairwise delay for a shared broadband bench input."""
    if not 1 <= windows <= 200 or not 0 <= low < high < RATE // 2:
        raise ValueError("expected 1–200 windows and a band below 192 kHz")
    if len(report) != 4 or len({entry["device"] for entry in report}) != 4:
        raise ValueError(
            "bench measurement needs one aligned session from each of four devices"
        )
    size = 4096
    tables = []
    boundaries = set()
    seen_files = set()
    for entry in report:
        if entry["rate_hz"] != RATE:
            raise ValueError("bench input must use the 384 kHz UTC grid")
        table = []
        for item in entry["files"]:
            start = item["utc_second"] * RATE + item["offset_samples"]
            stop = start + item["samples"]
            name = Path(item["file"])
            if name.name != str(name):
                raise ValueError("bench report must use local WAV filenames")
            path = directory / name
            info = path.stat()
            identity = (info.st_dev, info.st_ino) if info.st_ino else path.resolve()
            if identity in seen_files:
                raise ValueError(f"{path}: repeated WAV in bench report")
            seen_files.add(identity)
            if not 0 <= item["offset_samples"] < RATE or stop <= start:
                raise ValueError(f"{path}: invalid UTC grid range")
            if table and start < table[-1][1]:
                raise ValueError(f"{path}: overlapping or unordered UTC grid ranges")
            table.append((start, stop, path))
            boundaries.update((start, stop))
        tables.append(table)

    # Window only where every recorder has a complete file range.
    spans = []
    for start, stop in itertools.pairwise(sorted(boundaries)):
        if stop - start < size:
            continue
        matches = [
            next((item for item in table if item[0] <= start and stop <= item[1]), None)
            for table in tables
        ]
        if all(matches):
            spans.append((start, (stop - start) // size, matches))
    total = sum(span[1] for span in spans)
    if not total:
        raise ValueError(
            "no simultaneous complete bench windows in the UTC grid report"
        )
    count = min(windows, total)
    selected = [(2 * i + 1) * total // (2 * count) for i in range(count)]

    fft_size = 2 * size
    oversampling = 32
    frequencies = np.fft.rfftfreq(fft_size, 1 / RATE)
    band = (frequencies >= low) & (frequencies <= high)
    taper = np.hanning(size)
    results: dict[tuple[int, int], list[float]] = {
        pair: [] for pair in itertools.combinations(range(4), 2)
    }
    dropped = dict.fromkeys(results, 0)
    skipped = 0
    verified_paths = set()
    for start, available, files in spans:
        for index in selected:
            if not skipped <= index < skipped + available:
                continue
            sample = start + (index - skipped) * size
            transforms = []
            for first, end, path in files:
                with wave.open(str(path), "rb") as wav:
                    if (wav.getframerate(), wav.getnchannels(), wav.getsampwidth()) != (
                        RATE,
                        1,
                        2,
                    ):
                        raise ValueError(f"{path}: expected mono 384 kHz PCM16")
                    if path not in verified_paths:
                        if wav.getnframes() != end - first:
                            raise ValueError(
                                f"{path}: length disagrees with UTC grid report"
                            )
                        # The header can still claim the original length after
                        # an interrupted copy. Check beyond the chosen windows.
                        wav.setpos(wav.getnframes() - 1)
                        if len(wav.readframes(1)) != 2:
                            raise ValueError(f"{path}: truncated bench WAV")
                        verified_paths.add(path)
                    wav.setpos(sample - first)
                    data = np.frombuffer(wav.readframes(size), dtype="<i2")
                if len(data) != size:
                    raise ValueError(f"{path}: incomplete bench window")
                spectrum = np.fft.rfft((data - data.mean()) * taper, fft_size)
                selected_band = spectrum * band
                # Normalizing an almost empty band can amplify the quantization
                # harmonics of an out-of-band tone into a perfect correlation.
                if np.linalg.norm(selected_band) < 0.01 * np.linalg.norm(spectrum):
                    selected_band.fill(0)
                transforms.append(selected_band)
            for (left, right), values in results.items():
                delay = delay_us(
                    transforms[left], transforms[right], fft_size, oversampling
                )
                if delay is None:
                    dropped[left, right] += 1
                else:
                    values.append(delay)
        skipped += available

    return [
        {
            "reference": report[left]["device"],
            "comparison": report[right]["device"],
            "windows": len(values),
            "rejected_windows": dropped[left, right],
            "median_delay_us": float(np.median(values)) if values else None,
            "p95_abs_delay_us": float(np.percentile(np.abs(values), 95))
            if values
            else None,
            "p99_abs_delay_us": float(np.percentile(np.abs(values), 99))
            if values
            else None,
            "max_abs_delay_us": float(max(np.abs(values))) if values else None,
        }
        for (left, right), values in results.items()
    ]


def input_paths(inputs: list[Path]) -> list[Path]:
    paths = []
    for path in inputs:
        if path.is_dir():
            parts = sorted(
                item
                for item in path.iterdir()
                if item.suffix.lower() == ".wav" and item.is_file()
            )
            if not parts:
                raise ValueError(f"{path}: no WAV files")
            paths.extend(parts)
        else:
            paths.append(path)
    return paths


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    describe = commands.add_parser(
        "inspect", help="show and validate embedded timing data"
    )
    describe.add_argument(
        "inputs", nargs="+", type=Path, help="WAV files or directories"
    )
    sync = commands.add_parser(
        "align", help="write aligned WAVs and print the UTC grid report"
    )
    sync.add_argument("inputs", nargs="+", type=Path, help="WAV files or directories")
    sync.add_argument("--output", required=True, type=Path)
    synthetic = commands.add_parser(
        "simulate", help="generate a four-device test dataset"
    )
    synthetic.add_argument("--output", required=True, type=Path)
    synthetic.add_argument("--seconds", default=4, type=int)
    benchmark = commands.add_parser(
        "measure", help="measure the six delays in a shared-input bench run"
    )
    benchmark.add_argument("report", type=Path)
    benchmark.add_argument("--input-dir", required=True, type=Path)
    benchmark.add_argument("--windows", type=int, default=20)
    benchmark.add_argument("--low-hz", type=int, default=20_000)
    benchmark.add_argument("--high-hz", type=int, default=160_000)
    args = parser.parse_args()
    try:
        if args.command == "inspect":
            result = [inspect(path) for path in input_paths(args.inputs)]
        elif args.command == "align":
            result = align(input_paths(args.inputs), args.output)
        elif args.command == "measure":
            result = measure(
                json.loads(args.report.read_text()),
                args.input_dir,
                args.windows,
                args.low_hz,
                args.high_hz,
            )
        else:
            result = [str(path) for path in simulate(args.output, args.seconds)]
    except (
        OSError,
        ValueError,
        struct.error,
        wave.Error,
        EOFError,
        KeyError,
        TypeError,
    ) as error:
        parser.exit(1, f"{error}\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
