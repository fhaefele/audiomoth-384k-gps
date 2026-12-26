#include "timing.h"

#include <ctype.h>
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static bool leap_year(unsigned year) {
    return year % 4 == 0 && (year % 100 != 0 || year % 400 == 0);
}

bool utc_seconds(unsigned year, unsigned month, unsigned day, unsigned hour,
                 unsigned minute, unsigned second, uint32_t *utc) {
    static const unsigned days[] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
    if (year < 2000 || year > 2099 || month < 1 || month > 12 || day < 1 ||
        day > days[month - 1] + (month == 2 && leap_year(year)) ||
        hour > 23 || minute > 59 || second > 59) return false;

    uint32_t total = day - 1;
    for (unsigned y = 1970; y < year; ++y) total += 365 + leap_year(y);
    for (unsigned m = 1; m < month; ++m) {
        total += days[m - 1] + (m == 2 && leap_year(year));
    }
    *utc = ((total * 24 + hour) * 60 + minute) * 60 + second;
    return true;
}

static char *trim(char *value) {
    while (isspace((unsigned char)*value)) ++value;
    char *end = value + strlen(value);
    while (end > value && isspace((unsigned char)end[-1])) --end;
    *end = '\0';
    return value;
}

static bool integer(const char *text, uint32_t low, uint32_t high, uint32_t *value) {
    if (!*text) return false;
    uint32_t result = 0;
    for (; *text; ++text) {
        if (*text < '0' || *text > '9') return false;
        unsigned digit = (unsigned)(*text - '0');
        if (result > (UINT32_MAX - digit) / 10) return false;
        result = result * 10 + digit;
    }
    if (result < low || result > high) return false;
    *value = result;
    return true;
}

static bool timestamp(const char *text, uint32_t *result) {
    if (strcmp(text, "\"next_pps\"") == 0) {
        *result = 0;
        return true;
    }
    if (strlen(text) != 20) return false;
    const char pattern[] = "dddd-dd-ddTdd:dd:ddZ";
    for (size_t i = 0; i < sizeof(pattern) - 1; ++i) {
        if (pattern[i] == 'd' ? !isdigit((unsigned char)text[i]) : text[i] != pattern[i]) {
            return false;
        }
    }
    unsigned year, month, day, hour, minute, second;
    if (sscanf(text, "%4u-%2u-%2uT%2u:%2u:%2uZ", &year, &month, &day,
               &hour, &minute, &second) != 6) return false;
    return utc_seconds(year, month, day, hour, minute, second, result);
}

bool parse_settings(char *contents, settings_t *settings, const char **error) {
    *settings = (settings_t){.gps_baud = 9600};
    unsigned seen = 0;
    for (char *line = contents; line; ) {
        char *next = strchr(line, '\n');
        if (next) *next++ = '\0';
        char *comment = strchr(line, '#');
        if (comment) *comment = '\0';
        char *key = trim(line);
        line = next;
        if (!*key) continue;

        char *equals = strchr(key, '=');
        if (!equals) {
            *error = "expected key = value";
            return false;
        }
        *equals++ = '\0';
        key = trim(key);
        char *value = trim(equals);
        unsigned field;
        bool valid;
        if (strcmp(key, "start_utc") == 0) {
            field = 1;
            valid = timestamp(value, &settings->start_utc);
        } else if (strcmp(key, "duration_seconds") == 0) {
            field = 2;
            valid = integer(value, 5, 28800, &settings->duration_seconds);
        } else if (strcmp(key, "segment_seconds") == 0) {
            field = 4;
            valid = integer(value, 5, MAX_SEGMENT_SECONDS, &settings->segment_seconds);
        } else if (strcmp(key, "gain") == 0) {
            static const char *names[] = {"\"low\"", "\"low-medium\"", "\"medium\"", "\"medium-high\"", "\"high\""};
            field = 8;
            for (settings->gain = 0; settings->gain < 5; ++settings->gain) {
                if (strcmp(value, names[settings->gain]) == 0) break;
            }
            valid = settings->gain < 5;
        } else if (strcmp(key, "gps_baud") == 0) {
            field = 16;
            valid = integer(value, 4800, 115200, &settings->gps_baud);
        } else {
            *error = "unknown settings key";
            return false;
        }
        if (!valid || (seen & field)) {
            *error = !valid ? "invalid settings value" : "duplicate settings key";
            return false;
        }
        seen |= field;
    }
    if ((seen & 15) != 15) {
        *error = "missing start_utc, duration_seconds, segment_seconds, or gain";
        return false;
    }
    return true;
}

uint64_t extend_capture(uint64_t current_ticks, uint16_t captured) {
    return current_ticks - (uint16_t)((uint16_t)current_ticks - captured);
}

int64_t adc_block_phase(uint64_t timer_ticks, uint32_t completed_blocks) {
    int64_t trigger_ticks = (int64_t)completed_blocks * DMA_SAMPLES * SAMPLE_TICKS;
    return (int64_t)(timer_ticks * CAPTURE_DIVIDER) - trigger_ticks;
}

bool adc_block_phase_valid(int64_t phase) {
    return phase >= ADC_CONVERSION_TICKS - ADC_PHASE_TOLERANCE &&
           phase <= ADC_CONVERSION_TICKS + ADC_PHASE_TOLERANCE;
}

int64_t sample_at_or_after(int64_t ticks) {
    return ticks / SAMPLE_TICKS + (ticks % SAMPLE_TICKS > 0);
}

static bool elapsed_valid(int64_t elapsed, uint32_t seconds) {
    int64_t expected = (int64_t)seconds * CLOCK_HZ;
    return elapsed >= expected - expected / 1000 && elapsed <= expected + expected / 1000;
}

/* Predict the UTC of each pulse independently of UART. Only an RMC can
   confirm this prediction. Never integrate clock error over a UART outage. */
uint32_t advance_pulse_clock(pulse_clock_t *clock, int64_t ticks) {
    if (!clock->utc || ticks <= clock->ticks) return 0;
    int64_t elapsed = ticks - clock->ticks;
    uint32_t seconds = (elapsed + CLOCK_HZ / 2) / CLOCK_HZ;
    /* Ignore off-grid glitches, keeping the previous good reference. */
    if (!seconds || !elapsed_valid(elapsed, seconds)) return 0;
    if (elapsed_valid(elapsed, seconds - 1) || elapsed_valid(elapsed, seconds + 1)) {
        /* More than one possible second count. Keep the remaining PCM raw. */
        clock->utc = 0;
        return 0;
    }
    clock->ticks = ticks;
    clock->utc += seconds;
    return clock->utc;
}

static bool consecutive_pulses(uint32_t first_sequence, int64_t first_ticks,
                               uint32_t sequence, int64_t ticks) {
    return sequence - first_sequence == 1 && elapsed_valid(ticks - first_ticks, 1);
}

bool segment_ready_to_close(uint64_t end, uint64_t consumed, const anchor_t *last) {
    return consumed >= end + 2 * SAMPLE_RATE ||
           (last && last->ticks >= (int64_t)(end * SAMPLE_TICKS));
}

/* Count only PCM in the file, excluding the extra anchors on either side
   of a rollover. Use the same one-second rule as sync.py good_intervals. */
uint32_t bracketed_samples(const anchor_t *anchors, uint32_t count,
                           uint64_t first, uint32_t written) {
    int64_t end = (int64_t)first + written;
    uint32_t covered = 0;
    for (uint32_t i = 1; i < count; ++i) {
        const anchor_t *a = &anchors[i - 1], *b = &anchors[i];
        if (a->flags != ANCHOR_VALID || b->flags != ANCHOR_VALID ||
            a->utc + 1 != b->utc ||
            !consecutive_pulses(a->sequence, a->ticks, b->sequence, b->ticks)) continue;
        int64_t left = sample_at_or_after(a->ticks);
        int64_t right = sample_at_or_after(b->ticks);
        if (left < (int64_t)first) left = (int64_t)first;
        if (right > end) right = end;
        if (right > left) covered += (uint32_t)(right - left);
    }
    return covered;
}

bool gps_label(gps_time_t *time, uint32_t sequence, int64_t ticks, uint32_t utc) {
    /* If PPS stops while RMC continues, later sentences still carry the
       previous edge number. Never relabel that edge or predict from it. */
    if (sequence == time->sequence && utc != time->utc) time->consecutive = 0;
    if (sequence <= time->sequence) return false;
    bool continuous = time->consecutive && time->utc + 1 == utc &&
                      consecutive_pulses(time->sequence, time->ticks, sequence, ticks);
    unsigned count = continuous ? 2 : 1;
    *time = (gps_time_t){sequence, utc, ticks, count};
    return continuous;
}

uint32_t gps_predict(const gps_time_t *time, uint32_t sequence, int64_t ticks) {
    if (time->consecutive < 2 ||
        !consecutive_pulses(time->sequence, time->ticks, sequence, ticks)) return 0;
    return time->utc + 1;
}

int16_t microphone_word(int16_t adc, bool invert, bool pps_high) {
    int32_t sample = invert ? -(int32_t)adc : adc;
    if (sample > 2047) sample = 2047;
    if (sample < -2048) sample = -2048;
    return (int16_t)(sample * 16 + pps_high);
}

void pack_microphones(int16_t *pcm, const int16_t *adc, size_t count, bool invert, bool pps_high) {
    for (size_t i = 0; i < count; ++i) pcm[i] = microphone_word(adc[i], invert, pps_high);
}

static void put32(uint8_t *bytes, uint32_t value) {
    for (unsigned i = 0; i < 4; ++i) bytes[i] = (uint8_t)(value >> (8 * i));
}

static void put64(uint8_t *bytes, uint64_t value) {
    put32(bytes, (uint32_t)value);
    put32(bytes + 4, (uint32_t)(value >> 32));
}

void wav_header(uint8_t header[WAV_HEADER_BYTES], uint32_t samples, uint32_t trailer) {
    memset(header, 0, WAV_HEADER_BYTES);
    memcpy(header, "RIFF", 4);
    put32(header + 4, WAV_HEADER_BYTES - 8 + samples * 2 + trailer);
    memcpy(header + 8, "WAVEfmt ", 8);
    put32(header + 16, 16);
    header[20] = 1;
    header[22] = 1;
    put32(header + 24, SAMPLE_RATE);
    put32(header + 28, 2 * SAMPLE_RATE);
    header[32] = 2;
    header[34] = 16;
    memcpy(header + 36, "JUNK", 4);
    put32(header + 40, WAV_HEADER_BYTES - 52);
    memcpy(header + WAV_HEADER_BYTES - 8, "data", 4);
    put32(header + WAV_HEADER_BYTES - 4, samples * 2);
}

void timing_header(uint8_t header[TIMING_HEADER_BYTES], uint64_t device,
                   uint64_t session, uint64_t first_sample, uint32_t flags,
                   uint32_t anchors) {
    put32(header, 1);
    put32(header + 4, CLOCK_HZ);
    put64(header + 8, device);
    put64(header + 16, session);
    put64(header + 24, first_sample);
    put32(header + 32, flags);
    put32(header + 36, anchors);
}

void encode_anchor(uint8_t bytes[ANCHOR_BYTES], const anchor_t *anchor) {
    put64(bytes, (uint64_t)anchor->ticks);
    put64(bytes + 8, anchor->utc);
    put32(bytes + 16, anchor->flags);
    put32(bytes + 20, anchor->sequence);
}

static int hex_digit(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

static unsigned two_digits(const char *text) {
    return (unsigned)(10 * (text[0] - '0') + text[1] - '0');
}

bool parse_rmc_utc(const char *sentence, uint32_t *utc) {
    if (strlen(sentence) < 20 || sentence[0] != '$' ||
        strncmp(sentence + 3, "RMC,", 4) != 0) return false;
    const char *check = strchr(sentence, '*');
    if (!check || strlen(check) != 3) return false;
    int high = hex_digit(check[1]);
    int low = hex_digit(check[2]);
    unsigned checksum = 0;
    for (const char *p = sentence + 1; p < check; ++p) checksum ^= (unsigned char)*p;
    if (high < 0 || low < 0 || checksum != (unsigned)(16 * high + low)) return false;

    const char *fields[9] = {0};
    size_t lengths[9] = {0};
    const char *p = sentence + 7;
    for (unsigned i = 0; i < 9; ++i) {
        fields[i] = p;
        while (p < check && *p != ',') ++p;
        lengths[i] = (size_t)(p - fields[i]);
        if (p == check && i < 8) return false;
        if (p < check) ++p;
    }
    const char *time = fields[0];
    const char *date = fields[8];
    if (lengths[0] < 6 || lengths[1] != 1 || fields[1][0] != 'A' ||
        lengths[8] != 6) return false;
    for (unsigned i = 0; i < 6; ++i) {
        if (!isdigit((unsigned char)time[i]) || !isdigit((unsigned char)date[i])) return false;
    }
    if (lengths[0] > 6) {
        if (lengths[0] == 7 || time[6] != '.') return false;
        for (size_t i = 7; i < lengths[0]; ++i) if (time[i] != '0') return false;
    }
    return utc_seconds(2000 + two_digits(date + 4), two_digits(date + 2), two_digits(date),
                       two_digits(time), two_digits(time + 2), two_digits(time + 4), utc);
}
