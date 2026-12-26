#ifndef TIMING_H
#define TIMING_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum {
    SAMPLE_RATE = 384000,
    CLOCK_HZ = 48000000,
    SAMPLE_TICKS = CLOCK_HZ / SAMPLE_RATE,
    CAPTURE_DIVIDER = 8,
    DMA_SAMPLES = 1024,
    ADC_CLOCK_DIVIDER = 4,
    ADC_ACQUISITION_CYCLES = 16,
    /* EFM32WG RM 28.3.2: acquisition plus one ADC cycle per output bit. */
    ADC_CONVERSION_TICKS = (ADC_ACQUISITION_CYCLES + 12) * ADC_CLOCK_DIVIDER,
    ADC_PHASE_TOLERANCE = 32,
    MAX_SEGMENT_SECONDS = 300,
    MAX_ANCHORS = MAX_SEGMENT_SECONDS + 4,
    WAV_HEADER_BYTES = 512,
    TIMING_HEADER_BYTES = 40,
    ANCHOR_BYTES = 24,
    ANCHOR_VALID = 1,
    FILE_CAPTURE_FAULT = 1
};

typedef struct {
    uint32_t start_utc;
    uint32_t duration_seconds;
    uint32_t segment_seconds;
    uint32_t gps_baud;
    unsigned gain;
} settings_t;

typedef struct {
    int64_t ticks;
    uint64_t utc;
    uint32_t flags;
    uint32_t sequence;
} anchor_t;

typedef struct {
    uint32_t sequence;
    uint32_t utc;
    int64_t ticks;
    unsigned consecutive;
} gps_time_t;

bool parse_settings(char *contents, settings_t *settings, const char **error);
bool parse_rmc_utc(const char *sentence, uint32_t *utc);
bool utc_seconds(unsigned year, unsigned month, unsigned day, unsigned hour,
                 unsigned minute, unsigned second, uint32_t *utc);
uint64_t extend_capture(uint64_t current_ticks, uint16_t captured);
int64_t adc_block_phase(uint64_t timer_ticks, uint32_t completed_blocks);
bool adc_block_phase_valid(int64_t phase);

static inline bool dma_ring_can_advance(uint32_t queued, uint32_t slots) {
    /* The other half is armed and the completed half needs a new destination. */
    return slots > 2 && queued < slots - 2;
}

int64_t sample_at_or_after(int64_t ticks);
uint32_t bracketed_samples(const anchor_t *anchors, uint32_t count,
                           uint64_t first, uint32_t written);
bool gps_label(gps_time_t *time, uint32_t sequence, int64_t ticks, uint32_t utc);
bool consecutive_pulses(uint32_t first_sequence, int64_t first_ticks,
                        uint32_t sequence, int64_t ticks);
bool gps_elapsed_valid(const anchor_t *previous, const anchor_t *next, uint32_t continuous_since);
uint32_t gps_predict(const gps_time_t *time, uint32_t sequence, int64_t ticks);
int16_t microphone_word(int16_t adc, bool invert, bool pps_high);
void pack_microphones(int16_t *pcm, const int16_t *adc, size_t count, bool invert, bool pps_high);
void wav_header(uint8_t header[WAV_HEADER_BYTES], uint32_t samples, uint32_t trailer);
void timing_header(uint8_t header[TIMING_HEADER_BYTES], uint64_t device,
                   uint64_t session, uint64_t first_sample, uint32_t flags,
                   uint32_t anchors);
void encode_anchor(uint8_t bytes[ANCHOR_BYTES], const anchor_t *anchor);

#endif
