#include "timing.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static void check_rmc(const char *payload, bool accepted, uint32_t expected) {
    char sentence[128];
    unsigned checksum = 0;
    for (const char *p = payload; *p; ++p) checksum ^= (unsigned char)*p;
    snprintf(sentence, sizeof(sentence), "$%s*%02X", payload, checksum);
    uint32_t utc;
    assert(parse_rmc_utc(sentence, &utc) == accepted);
    if (accepted) assert(utc == expected);
    sentence[strlen(sentence) - 1] = 'Z';
    assert(!parse_rmc_utc(sentence, &utc));
}

static void check_adc_cadence(uint32_t first_block) {
    /* Each block advances TIMER3 by 16,000 counts, giving 512 alignments
       with its 16-bit rollover. */
    for (uint32_t block = first_block; block < first_block + 512; ++block) {
        int64_t trigger = (int64_t)block * DMA_SAMPLES * SAMPLE_TICKS;
        int64_t completion = trigger + ADC_CONVERSION_TICKS;
        for (int jitter = -16; jitter <= 16; ++jitter) {
            uint64_t observed = (completion + jitter) / CAPTURE_DIVIDER;
            uint64_t now = observed + 256;
            int64_t phase = adc_block_phase(extend_capture(now, (uint16_t)observed), block);
            assert(adc_block_phase_valid(phase));

            /* A missed trigger shifts every subsequent completed block by one sample. */
            uint64_t skipped = (completion + jitter + SAMPLE_TICKS) / CAPTURE_DIVIDER;
            uint64_t extra = (completion + jitter - SAMPLE_TICKS) / CAPTURE_DIVIDER;
            assert(!adc_block_phase_valid(adc_block_phase(skipped, block)));
            assert(!adc_block_phase_valid(adc_block_phase(extra, block)));
            assert(!adc_block_phase_valid(adc_block_phase(observed, block + 1)));
        }
    }
}

static void check_timing_coverage(void) {
    /* A long pre-roll, a fractional PPS, and a file split between pulses. */
    const uint64_t first = UINT64_C(10000000000);
    int64_t tick = (int64_t)first * SAMPLE_TICKS - 37;
    anchor_t points[] = {
        {tick - CLOCK_HZ, 99, ANCHOR_VALID, 9},
        {tick, 100, ANCHOR_VALID, 10},
        {tick + CLOCK_HZ, 101, ANCHOR_VALID, 11},
        {tick + 2 * CLOCK_HZ, 102, ANCHOR_VALID, 12},
    };
    assert(bracketed_samples(points, 0, first, SAMPLE_RATE) == 0);
    assert(bracketed_samples(points, 2, first, SAMPLE_RATE) == 0);
    uint32_t cut = SAMPLE_RATE + 79;
    assert(bracketed_samples(points, 4, first, cut) == cut);
    assert(bracketed_samples(points + 2, 2, first + cut, SAMPLE_RATE) == SAMPLE_RATE - 79);
    assert(bracketed_samples(points, 3, first, cut) == SAMPLE_RATE);
    ++points[3].utc;
    assert(bracketed_samples(points, 4, first, cut) == SAMPLE_RATE);
    --points[3].utc;
    ++points[3].sequence;
    assert(bracketed_samples(points, 4, first, cut) == SAMPLE_RATE);
    --points[3].sequence;
    points[3].ticks += CLOCK_HZ / 1000 + 1;
    assert(bracketed_samples(points, 4, first, cut) == SAMPLE_RATE);
}

static void check_short_final_part(void) {
    /* A -100 ppm recorder ends both parts just after the respective pulse.
       RMC arrives 100 ms later. The previous file still needs pulse 6
       when the one-second final part finishes writing PCM. */
    anchor_t points[8];
    for (unsigned i = 0; i < 8; ++i) {
        int64_t ticks = (int64_t)i * (CLOCK_HZ - CLOCK_HZ / 10000);
        points[i] = (anchor_t){ticks, 1800000000 + i, ANCHOR_VALID, i + 1};
    }
    const uint32_t split = 5 * SAMPLE_RATE, end = 6 * SAMPLE_RATE;
    assert(bracketed_samples(points, 6, 0, split) == split - 192);
    assert(!segment_ready_to_close(split, end, &points[5]));
    assert(!segment_ready_to_close(end, end, &points[5]));
    uint32_t rmc6 = (uint32_t)sample_at_or_after(points[6].ticks) + SAMPLE_RATE / 10;
    assert(segment_ready_to_close(split, rmc6, &points[6]));
    assert(!segment_ready_to_close(end, rmc6, &points[6]));
    assert(segment_ready_to_close(end, rmc6 + SAMPLE_RATE, &points[7]));
    assert(bracketed_samples(points, 7, 0, split) == split);
    assert(bracketed_samples(points + 5, 3, split, end - split) == end - split);
    assert(segment_ready_to_close(end, end + 2 * SAMPLE_RATE, NULL));
}

static void check_pulse_clock(void) {
    const int64_t start = INT64_C(10000000000) * SAMPLE_TICKS;
    const uint32_t utc = 1800000000;
    pulse_clock_t clock = {start, utc};
    /* Observe eight hours of PPS without UART. Lose one pulse after 20
       minutes, then reacquire after a short second outage and a glitch. */
    for (uint32_t i = 1; i <= 28800; ++i) {
        if (i == 1201 || (i >= 3600 && i < 3605)) continue;
        int64_t ticks = start + (int64_t)i * (CLOCK_HZ + CLOCK_HZ / 2000);
        if (i == 3605) assert(!advance_pulse_clock(&clock, ticks - CLOCK_HZ / 4));
        assert(advance_pulse_clock(&clock, ticks) == utc + i);
    }
    const uint32_t gaps[] = {1200, 28800};
    for (unsigned i = 0; i < sizeof(gaps) / sizeof(gaps[0]); ++i) {
        /* After this much missing PPS even a one-second slip can fit.
           No later pulse can resolve the ambiguous label. */
        clock = (pulse_clock_t){start, utc};
        int64_t ticks = start + (int64_t)gaps[i] * CLOCK_HZ;
        assert(!advance_pulse_clock(&clock, ticks));
        assert(!advance_pulse_clock(&clock, ticks + CLOCK_HZ));
    }
}

static void check_dma_ring(void) {
    enum { SLOTS = 8 };
    /* Start before a physical ring wrap and let the writer stall. */
    uint32_t head = SLOTS - 1, tail = head;
    while (dma_ring_can_advance(head - tail, SLOTS)) {
        uint32_t next = (head + 2) % SLOTS;
        for (uint32_t block = tail; block <= head + 1; ++block) {
            assert(next != block % SLOTS);
        }
        ++head;
    }
    assert(head - tail == SLOTS - 2);
    assert((head + 2) % SLOTS == tail % SLOTS);
    ++tail;
    assert(dma_ring_can_advance(head - tail, SLOTS));
}

static void write_fixture(const char *path) {
    uint8_t bytes[WAV_HEADER_BYTES];
    wav_header(bytes, 16, 8 + TIMING_HEADER_BYTES + ANCHOR_BYTES);
    FILE *file = fopen(path, "wb");
    assert(file);
    assert(fwrite(bytes, 1, sizeof(bytes), file) == sizeof(bytes));
    for (unsigned i = 0; i < 16; ++i) {
        uint16_t word = (uint16_t)microphone_word(-1200, false, i >= 9);
        assert(fputc(word & 255, file) != EOF);
        assert(fputc(word >> 8, file) != EOF);
    }
    const uint8_t chunk[8] = {'m', 'p', 'p', 's', TIMING_HEADER_BYTES + ANCHOR_BYTES, 0, 0, 0};
    assert(fwrite(chunk, 1, sizeof(chunk), file) == sizeof(chunk));
    timing_header(bytes, 42, 17, 100, 0, 1);
    assert(fwrite(bytes, 1, TIMING_HEADER_BYTES, file) == TIMING_HEADER_BYTES);
    anchor_t anchor = {108 * SAMPLE_TICKS + 48, 1800000000, ANCHOR_VALID, 3};
    encode_anchor(bytes, &anchor);
    assert(fwrite(bytes, 1, ANCHOR_BYTES, file) == ANCHOR_BYTES);
    assert(fclose(file) == 0);
}

int main(int argc, char **argv) {
    assert(CLOCK_HZ == SAMPLE_RATE * SAMPLE_TICKS);
    assert(ADC_CONVERSION_TICKS == 112);
    assert(ADC_CONVERSION_TICKS < SAMPLE_TICKS);
    const uint32_t last_block = UINT64_C(28800) * SAMPLE_RATE / DMA_SAMPLES;
    assert(last_block == 10800000);
    check_adc_cadence(1);
    check_adc_cadence(last_block - 511);
    check_dma_ring();
    check_timing_coverage();
    check_short_final_part();
    check_pulse_clock();
    uint32_t utc;
    assert(utc_seconds(2027, 1, 15, 20, 0, 0, &utc) && utc == 1800043200);
    assert(utc_seconds(2024, 2, 29, 23, 59, 59, &utc));
    assert(!utc_seconds(2025, 2, 29, 23, 59, 59, &utc));
    assert(!utc_seconds(2024, 0, 29, 23, 59, 59, &utc));
    assert(!utc_seconds(2024, 2, 29, 23, 59, 60, &utc));
    assert(utc_seconds(2024, 3, 1, 0, 0, 0, &utc));
    check_rmc("GNRMC,000000.00,A,5500.000,N,01200.000,E,0,0,010324,,,A", true, utc);
    check_rmc("GPRMC,000000.000,A,5500.0,N,01200.0,E,0,0,010324,,,A", true, utc);
    check_rmc("GPRMC,000000,A,5500.0,N,01200.0,E,0,0,010324", true, utc);
    check_rmc("GPRMC,000000.10,A,5500.0,N,01200.0,E,0,0,010324,,,A", false, 0);
    check_rmc("GPRMC,000000.00,V,,,,,,,010324,,,N", false, 0);
    check_rmc("GPRMC,000000.00,A,5500.0,N,01200.0,E,0,0,310224,,,A", false, 0);
    assert(!parse_rmc_utc("$GPRMC,000000,A", &utc));

    settings_t settings;
    const char *error;
    char config[] = "# bench\r\nstart_utc = 2027-01-15T20:00:00Z\nduration_seconds = 20\nsegment_seconds = 10\ngain = \"medium\"\n";
    assert(parse_settings(config, &settings, &error));
    assert(settings.start_utc == 1800043200 && settings.duration_seconds == 20 &&
           settings.segment_seconds == 10 && settings.gps_baud == 9600 && settings.gain == 2);
    char bad[] = "duration_seconds = 429496729600\n";
    assert(!parse_settings(bad, &settings, &error));
    char duplicate[] = "gps_baud = 9600\ngps_baud = 9600\n";
    assert(!parse_settings(duplicate, &settings, &error));

    assert(extend_capture(65540, 65534) == 65534);
    assert(extend_capture(131077, 3) == 131075);
    for (uint64_t base = 65536; base <= 10 * 65536; base += 65536) {
        for (int offset = -20; offset <= 20; ++offset) {
            uint64_t event = (uint64_t)((int64_t)base + offset);
            assert(extend_capture(base + 22, (uint16_t)event) == event);
        }
    }
    for (int64_t edge = -127; edge <= 129; ++edge) {
        int64_t first = sample_at_or_after(edge);
        assert(first * SAMPLE_TICKS >= edge && (first - 1) * SAMPLE_TICKS < edge);
    }

    gps_time_t clock = {0};
    assert(!gps_label(&clock, 10, 333, 1800000000));
    assert(gps_predict(&clock, 11, CLOCK_HZ + 340) == 0);
    assert(gps_label(&clock, 11, CLOCK_HZ + 340, 1800000001));
    assert(!gps_label(&clock, 11, CLOCK_HZ + 340, 1800000001));
    assert(gps_predict(&clock, 12, 2 * CLOCK_HZ + 350) == 1800000002);
    assert(gps_predict(&clock, 12, 3 * CLOCK_HZ + 350) == 0);
    assert(!gps_label(&clock, 12, 3 * CLOCK_HZ + 350, 1800000003));
    assert(gps_label(&clock, 13, 4 * CLOCK_HZ + 360, 1800000004));
    assert(gps_predict(&clock, 14, 5 * CLOCK_HZ + 365) == 1800000005);
    /* PPS disappears while RMC keeps arriving. A matching duplicate is
       harmless. A different UTC for the same pulse must break lock. */
    assert(!gps_label(&clock, 13, clock.ticks, 1800000004));
    assert(gps_predict(&clock, 14, 5 * CLOCK_HZ + 365) == 1800000005);
    assert(!gps_label(&clock, 13, clock.ticks, 1800000005));
    assert(!gps_predict(&clock, 14, 5 * CLOCK_HZ + 365));
    assert(!gps_label(&clock, 14, 6 * CLOCK_HZ + 370, 1800000006));
    assert(gps_label(&clock, 15, 7 * CLOCK_HZ + 380, 1800000007));
    assert(microphone_word(1024, false, true) == 16385);
    assert(microphone_word(-2048, false, false) == -32768);
    assert(microphone_word(-2048, true, true) == 32753);
    for (int16_t sample = -2048; sample <= 2047; ++sample) {
        assert((microphone_word(sample, false, true) & ~1) == sample * 16);
    }
    if (argc > 1) write_fixture(argv[1]);
    puts("C timing checks passed");
    return 0;
}
