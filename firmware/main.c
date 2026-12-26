#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "audiomoth.h"
#include "em_adc.h"
#include "em_cmu.h"
#include "em_dma.h"
#include "em_gpio.h"
#include "em_prs.h"
#include "em_timer.h"
#include "em_usart.h"
#include "ff.h"
#include "pinouts.h"
#include "timing.h"

enum {
    WRITE_SAMPLES = 8192,
    RING_BLOCKS = (AM_EXTERNAL_SRAM_SIZE_IN_BYTES - 32 * 1024) / (2 * DMA_SAMPLES),
    UART_QUEUE = 512,
    EDGE_QUEUE = 32,
    RECENT_PULSES = 8,
    ADC_APERTURE_TICKS = 37,
    FIRST_SAMPLE_TICKS = SAMPLE_TICKS + ADC_APERTURE_TICKS,
    TIMER_WRAP_TICKS = 65536,
    CLOCK_WRAP_CYCLES = TIMER_WRAP_TICKS * CAPTURE_DIVIDER,
    CAPTURE_FLAGS = TIMER_IF_OF | TIMER_IF_CC0 | TIMER_IF_CC1 | TIMER_IF_CC2 |
                    TIMER_IF_ICBOF0 | TIMER_IF_ICBOF1 | TIMER_IF_ICBOF2,
    FAULT_RING = 1,
    FAULT_ADC = 2,
    FAULT_TIMER = 4,
    FAULT_EDGE_QUEUE = 8,
    FAULT_DMA = 16,
    FAULT_CADENCE = 32,
    INPUT_LEVEL_UNKNOWN = 0,
    INPUT_LEVEL_LOW = 1,
    INPUT_LEVEL_HIGH = 2
};

typedef struct {
    int64_t ticks;
    uint32_t sequence;
    bool high;
} edge_t;

typedef struct {
    int64_t ticks;
    uint32_t sequence;
    uint32_t expected_utc;
} pulse_t;

typedef struct {
    uint32_t sequence;
    uint8_t byte;
} uart_byte_t;

typedef struct {
    int64_t sample;
    bool high;
} marker_t;

typedef struct {
    FIL file;
    char partial[64];
    char final[64];
    uint64_t first;
    uint64_t end;
    uint32_t written;
    uint32_t anchor_count;
    anchor_t *anchors;
    bool open;
} segment_t;

static int16_t *const ring = (int16_t *)AM_EXTERNAL_SRAM_START_ADDRESS;
static int16_t *const staging = (int16_t *)(AM_EXTERNAL_SRAM_START_ADDRESS + RING_BLOCKS * DMA_SAMPLES * 2);
static anchor_t *const anchor_buffers = (anchor_t *)(AM_EXTERNAL_SRAM_START_ADDRESS +
                                                   AM_EXTERNAL_SRAM_SIZE_IN_BYTES - 16 * 1024);
typedef char anchor_buffers_fit[2 * MAX_ANCHORS * sizeof(anchor_t) <= 16 * 1024 ? 1 : -1];

static int16_t dma_discard[DMA_SAMPLES];
static edge_t edges[EDGE_QUEUE];
static pulse_t recent_pulses[RECENT_PULSES];
static uart_byte_t uart_bytes[UART_QUEUE];
static marker_t markers[EDGE_QUEUE];
static volatile uint32_t audio_head, audio_tail, edge_head, edge_tail, uart_head, uart_tail;
static volatile uint32_t faults, uart_loss, pulse_sequence, wraps;
static volatile uint32_t verified_blocks;
static uint64_t timer_base;
static uint32_t last_wrap_cycles;
static int32_t first_block_phase, last_block_phase;
static uint32_t queue_peak, worst_write_cycles;
static uint32_t marker_head, marker_tail;
static unsigned pps_level;
static bool invert_microphone;
static uint64_t device_id, session_id, wanted_end, samples_written, samples_bracketed;
static uint32_t start_utc, segment_number, staging_count, references;
static bool started, waiting_for_final_anchor;
static bool capture_active;
static const char *failure;
static anchor_t last_anchor;
static bool last_anchor_available;
static pulse_clock_t pulse_clock;
static segment_t segments[2];
static segment_t *current, *closing;
static gps_time_t gps_time;
static size_t sentence_length;
static settings_t settings;
static uint8_t firmware_version[AM_FIRMWARE_VERSION_LENGTH] = {0, 1, 0};
static uint8_t firmware_description[AM_FIRMWARE_DESCRIPTION_LENGTH] = "384k GPS Prototype";

static void set_failure(const char *error) {
    if (!failure) failure = error;
}

static void capture_fault(uint32_t flags) {
    __atomic_fetch_or(&faults, flags, __ATOMIC_RELAXED);
    /* A pending ADC request can repeatedly assert CH0DONE when both DMA
       descriptors are exhausted. Let the foreground finalize the recording. */
    DMA_IntDisable(DMA_IEN_CH0DONE);
}

static int16_t *audio_slot(uint32_t block) {
    return ring + (block % RING_BLOCKS) * DMA_SAMPLES;
}

void AudioMoth_handleSwitchInterrupt(void) { }
void AudioMoth_handleMicrophoneChangeInterrupt(void) { }
void AudioMoth_handleMicrophoneInterrupt(int16_t sample) { (void)sample; }
void AudioMoth_timezoneRequested(int32_t *hours, int32_t *minutes) {
    *hours = *minutes = 0;
}
void AudioMoth_usbFirmwareVersionRequested(uint8_t **version) {
    *version = firmware_version;
}
void AudioMoth_usbFirmwareDescriptionRequested(uint8_t **description) {
    *description = firmware_description;
}
void AudioMoth_usbApplicationPacketRequested(uint32_t type, uint8_t *buffer, uint32_t size) {
    (void)type; (void)buffer; (void)size;
}
void AudioMoth_usbApplicationPacketReceived(uint32_t type, uint8_t *rx, uint8_t *tx, uint32_t size) {
    (void)type; (void)rx; (void)tx; (void)size;
}

void AudioMoth_handleDirectMemoryAccessInterrupt(bool primary, int16_t **next) {
    /* The upstream handler always rearms this descriptor after the callback. */
    *next = dma_discard;
    if (faults) return;

    if (ADC_IntGet(ADC0) & ADC_IF_SINGLEOF) {
        capture_fault(FAULT_ADC);
        return;
    }
    const DMA_DESCRIPTOR_TypeDef *completed = (const void *)(primary ? DMA->CTRLBASE : DMA->ALTCTRLBASE);
    const DMA_DESCRIPTOR_TypeDef *active = (const void *)(primary ? DMA->ALTCTRLBASE : DMA->CTRLBASE);
    uint32_t head = audio_head;
    if (primary != ((head & 1u) == 0) || (DMA->IF & DMA_IF_ERR) ||
        (completed->CTRL & _DMA_CTRL_CYCLE_CTRL_MASK) != _DMA_CTRL_CYCLE_CTRL_INVALID ||
        (active->CTRL & _DMA_CTRL_CYCLE_CTRL_MASK) != _DMA_CTRL_CYCLE_CTRL_PINGPONG) {
        capture_fault(FAULT_DMA);
        return;
    }
    unsigned queued = head - audio_tail;
    if (!dma_ring_can_advance(queued, RING_BLOCKS)) {
        capture_fault(FAULT_RING);
        return;
    }
    *next = audio_slot(head + 2);
    if (queued + 1 > queue_peak) queue_peak = queued + 1;
    __DMB();
    audio_head = head + 1;
}

static void enqueue_edge(uint64_t timer_ticks, bool high) {
    if (edge_head - edge_tail >= EDGE_QUEUE) {
        capture_fault(FAULT_EDGE_QUEUE);
        return;
    }
    if (high) ++pulse_sequence;
    edges[edge_head % EDGE_QUEUE] = (edge_t){
        (int64_t)(timer_ticks * CAPTURE_DIVIDER) - FIRST_SAMPLE_TICKS,
        pulse_sequence, high
    };
    __DMB();
    ++edge_head;
}

void TIMER3_IRQHandler(void) {
    uint32_t flags = TIMER_IntGet(TIMER3) & CAPTURE_FLAGS;
    TIMER_IntClear(TIMER3, flags);
    if (flags & TIMER_IF_OF) {
        uint32_t now_cycles = DWT->CYCCNT;
        if (now_cycles - last_wrap_cycles >= 2u * CLOCK_WRAP_CYCLES) capture_fault(FAULT_TIMER);
        last_wrap_cycles = now_cycles;
        timer_base += TIMER_WRAP_TICKS;
        ++wraps;
    }
    if (flags & (TIMER_IF_ICBOF0 | TIMER_IF_ICBOF1 | TIMER_IF_ICBOF2)) {
        capture_fault(FAULT_TIMER);
    }
    if (!(flags & (TIMER_IF_CC0 | TIMER_IF_CC1 | TIMER_IF_CC2))) return;

    uint16_t adc = flags & TIMER_IF_CC0 ? TIMER_CaptureGet(TIMER3, 0) : 0;
    uint16_t rising = flags & TIMER_IF_CC1 ? TIMER_CaptureGet(TIMER3, 1) : 0;
    uint16_t falling = flags & TIMER_IF_CC2 ? TIMER_CaptureGet(TIMER3, 2) : 0;
    /* A second capture can share the same interrupt flag. Only check FIFOs
       popped above, since a different channel may just have received an edge. */
    uint32_t status = TIMER3->STATUS;
    if (((flags & TIMER_IF_CC0) && (status & TIMER_STATUS_ICV0)) ||
        ((flags & TIMER_IF_CC1) && (status & TIMER_STATUS_ICV1)) ||
        ((flags & TIMER_IF_CC2) && (status & TIMER_STATUS_ICV2))) {
        capture_fault(FAULT_TIMER);
        return;
    }
    uint16_t now = TIMER_CounterGet(TIMER3);
    uint64_t now_extended = timer_base + now;
    if ((TIMER3->IF & TIMER_IF_OF) && now < TIMER_WRAP_TICKS / 2) {
        now_extended += TIMER_WRAP_TICKS;
    }

    if ((flags & TIMER_IF_CC0) && !faults) {
        uint32_t block = verified_blocks + 1;
        int64_t phase = adc_block_phase(extend_capture(now_extended, adc), block);
        last_block_phase = phase > INT32_MAX ? INT32_MAX :
                           phase < INT32_MIN ? INT32_MIN : (int32_t)phase;
        if (block == 1) first_block_phase = last_block_phase;
        if (adc_block_phase_valid(phase)) verified_blocks = block;
        else capture_fault(FAULT_CADENCE);
    }
    if (!(flags & (TIMER_IF_CC1 | TIMER_IF_CC2))) return;

    uint64_t rise = extend_capture(now_extended, rising);
    uint64_t fall = extend_capture(now_extended, falling);
    if ((flags & (TIMER_IF_CC1 | TIMER_IF_CC2)) == (TIMER_IF_CC1 | TIMER_IF_CC2) && fall < rise) {
        enqueue_edge(fall, false);
        enqueue_edge(rise, true);
    } else {
        if (flags & TIMER_IF_CC1) enqueue_edge(rise, true);
        if (flags & TIMER_IF_CC2) enqueue_edge(fall, false);
    }
}

void UART1_RX_IRQHandler(void) {
    uint32_t flags = USART_IntGet(UART1);
    USART_IntClear(UART1, flags);
    if (flags & (UART_IF_RXOF | UART_IF_FERR | UART_IF_PERR)) ++uart_loss;
    while (UART1->STATUS & UART_STATUS_RXDATAV) {
        uint8_t byte = USART_Rx(UART1);
        if (uart_head - uart_tail >= UART_QUEUE) {
            ++uart_loss;
            continue;
        }
        uart_bytes[uart_head % UART_QUEUE] = (uart_byte_t){pulse_sequence, byte};
        __DMB();
        ++uart_head;
    }
}

static void setup_uart(void) {
    CMU_ClockEnable(cmuClock_UART1, true);
    GPIO_PinModeSet(gpioPortB, 10, gpioModeInputPull, true);
    USART_InitAsync_TypeDef init = USART_INITASYNC_DEFAULT;
    init.enable = usartDisable;
    init.baudrate = settings.gps_baud;
    USART_InitAsync(UART1, &init);
    UART1->ROUTE = UART_ROUTE_RXPEN | UART_ROUTE_LOCATION_LOC2;
    USART_IntClear(UART1, _UART_IF_MASK);
    USART_IntEnable(UART1, UART_IEN_RXDATAV | UART_IEN_RXOF | UART_IEN_FERR | UART_IEN_PERR);
    NVIC_EnableIRQ(UART1_RX_IRQn);
    USART_Enable(UART1, usartEnableRx);
}

static bool setup_capture(void) {
    if (CMU_ClockFreqGet(cmuClock_TIMER2) != CLOCK_HZ ||
        CMU_ClockFreqGet(cmuClock_TIMER3) != CLOCK_HZ) return false;

    AudioMoth_ignoreExternalMicrophone(true);
    AudioMoth_enableMicrophone(AM_NORMAL_GAIN_RANGE, settings.gain, ADC_CLOCK_DIVIDER,
                               ADC_ACQUISITION_CYCLES, 1);
    invert_microphone = AudioMoth_hasInvertedOutput();

    CMU_ClockEnable(cmuClock_PRS, true);
    CMU_ClockEnable(cmuClock_TIMER0, true);
    CMU_ClockEnable(cmuClock_TIMER2, true);
    CMU_ClockEnable(cmuClock_TIMER3, true);

    /* Prime the ADC reference before sample zero. This software conversion
       happens with PRS disconnected and its result is discarded before DMA. */
    PRS_SourceSignalSet(0, 0, 0, prsEdgeOff);
    ADC_Start(ADC0, adcStartSingle);
    AudioMoth_delay(1);
    if (!(ADC0->STATUS & ADC_STATUS_SINGLEDV)) {
        AudioMoth_disableMicrophone();
        return false;
    }
    (void)ADC_DataSingleGet(ADC0);
    ADC_IntClear(ADC0, ADC_IF_SINGLE | ADC_IF_SINGLEOF);
    AudioMoth_initialiseDirectMemoryAccess(audio_slot(0), audio_slot(1), DMA_SAMPLES);
    /* The SDK IRQ dispatcher treats every enabled flag as a channel index.
       Keep the bus error latched for our checks, outside that dispatcher. */
    DMA_IntDisable(DMA_IEN_ERR);

    GPIO_PinModeSet(gpioPortA, 8, gpioModeInputPull, false);
    GPIO_IntConfig(gpioPortA, 8, false, false, false);
    pps_level = GPIO_PinInGet(gpioPortA, 8) ? INPUT_LEVEL_HIGH : INPUT_LEVEL_LOW;
    PRS_SourceSignalSet(0, PRS_CH_CTRL_SOURCESEL_TIMER2, PRS_CH_CTRL_SIGSEL_TIMER2OF, prsEdgeOff);
    PRS_SourceSignalSet(1, PRS_CH_CTRL_SOURCESEL_GPIOH, PRS_CH_CTRL_SIGSEL_GPIOPIN8, prsEdgeOff);
    PRS_SourceSignalSet(2, 0, 0, prsEdgeOff);
    PRS_SourceSignalSet(3, PRS_CH_CTRL_SOURCESEL_ADC0, PRS_CH_CTRL_SIGSEL_ADC0SINGLE, prsEdgeOff);
    PRS_SourceSignalSet(4, PRS_CH_CTRL_SOURCESEL_TIMER0, PRS_CH_CTRL_SIGSEL_TIMER0OF, prsEdgeOff);

    TIMER_Init_TypeDef timer = TIMER_INIT_DEFAULT;
    timer.enable = false;
    timer.riseAction = timerInputActionStart;
    TIMER_Init(TIMER2, &timer);
    TIMER_TopSet(TIMER2, SAMPLE_TICKS - 1);

    timer.riseAction = timerInputActionNone;
    timer.prescale = timerPrescale8;
    timer.sync = true;
    TIMER_Init(TIMER3, &timer);
    TIMER_TopSet(TIMER3, TIMER_WRAP_TICKS - 1);

    /* TIMER0 clocks from actual ADC results. Stamp every block's final
       conversion in TIMER3 independently of DMA and interrupt latency. */
    TIMER_Init_TypeDef adc_counter = TIMER_INIT_DEFAULT;
    adc_counter.enable = false;
    adc_counter.clkSel = timerClkSelCC1;
    adc_counter.sync = true;
    TIMER_Init(TIMER0, &adc_counter);
    TIMER_TopSet(TIMER0, DMA_SAMPLES - 1);

    TIMER_InitCC_TypeDef capture = TIMER_INITCC_DEFAULT;
    capture.prsInput = true;
    capture.prsSel = timerPRSSELCh2;
    capture.mode = timerCCModeCapture;
    TIMER_InitCC(TIMER2, 0, &capture);
    capture.prsSel = timerPRSSELCh3;
    capture.mode = timerCCModeOff;
    TIMER_InitCC(TIMER0, 1, &capture);
    capture.prsSel = timerPRSSELCh4;
    capture.mode = timerCCModeCapture;
    TIMER_InitCC(TIMER3, 0, &capture);

    capture.prsSel = timerPRSSELCh1;
    TIMER_InitCC(TIMER3, 1, &capture);
    capture.edge = timerEdgeFalling;
    TIMER_InitCC(TIMER3, 2, &capture);

    NVIC_SetPriorityGrouping(0);
    NVIC_SetPriority(TIMER3_IRQn, 0);
    NVIC_SetPriority(UART1_RX_IRQn, 1);
    NVIC_SetPriority(DMA_IRQn, 2);
    TIMER_IntClear(TIMER3, _TIMER_IF_MASK);
    TIMER_IntEnable(TIMER3, CAPTURE_FLAGS);
    NVIC_EnableIRQ(TIMER3_IRQn);
    setup_uart();

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    capture_active = true;

    /* TIMER2 starts on the PRS pulse and synchronously starts TIMER0 and TIMER3.
       The first TIMER2 overflow triggers the first ADC conversion. */
    PRS_PulseTrigger(1u << 2);
    return true;
}

static void stop_capture(void) {
    if (!capture_active) return;
    TIMER_Enable(TIMER2, false);
    TIMER_Enable(TIMER0, false);
    NVIC_DisableIRQ(TIMER3_IRQn);
    TIMER_Enable(TIMER3, false);
    NVIC_DisableIRQ(UART1_RX_IRQn);
    USART_Enable(UART1, usartDisable);
    if (ADC_IntGet(ADC0) & ADC_IF_SINGLEOF) capture_fault(FAULT_ADC);
    if (DMA->IF & DMA_IF_ERR) capture_fault(FAULT_DMA);
    AudioMoth_disableMicrophone();
    capture_active = false;
}

static bool write_bytes(FIL *file, const void *data, UINT size) {
    UINT written = 0;
    uint32_t before = DWT->CYCCNT;
    FRESULT result = f_write(file, data, size, &written);
    uint32_t elapsed = DWT->CYCCNT - before;
    if (elapsed > worst_write_cycles) worst_write_cycles = elapsed;
    return result == FR_OK && written == size;
}

/* newlib-nano does not support long long in printf. */
static void format_count(char text[24], uint64_t count) {
    if (count >= 1000000000u) {
        snprintf(text, 24, "%lu%09lu", (unsigned long)(count / 1000000000u),
                 (unsigned long)(count % 1000000000u));
    } else {
        snprintf(text, 24, "%lu", (unsigned long)count);
    }
}

static bool status_file(const char *message) {
    FIL file;
    if (f_open(&file, "STATUS.TXT", FA_CREATE_ALWAYS | FA_WRITE) != FR_OK) return false;
    char sample_count[24], bracketed[24];
    format_count(sample_count, samples_written);
    format_count(bracketed, samples_bracketed);
    char line[512];
    int length = snprintf(line, sizeof(line),
                          "%s\r\ncapture_flags=%lu\r\nuart_losses=%lu\r\n"
                          "pps_edges=%lu\r\nutc_anchors=%lu\r\n"
                          "dma_blocks=%lu\r\nverified_adc_blocks=%lu\r\n"
                          "first_adc_phase_ticks=%ld\r\nlast_adc_phase_ticks=%ld\r\n"
                          "samples_written=%s\r\nsamples_bracketed=%s\r\n"
                          "queue_peak=%lu/%u\r\nlongest_write_us=%lu\r\n",
                          message, (unsigned long)faults, (unsigned long)uart_loss,
                          (unsigned long)pulse_sequence, (unsigned long)references,
                          (unsigned long)audio_head, (unsigned long)verified_blocks,
                          (long)first_block_phase, (long)last_block_phase,
                          sample_count, bracketed,
                          (unsigned long)queue_peak, RING_BLOCKS - 2,
                          (unsigned long)(worst_write_cycles / (CLOCK_HZ / 1000000)));
    bool ok = length > 0 && length < (int)sizeof(line) && write_bytes(&file, line, (UINT)length);
    return f_close(&file) == FR_OK && ok;
}

static bool read_settings(void) {
    FIL file;
    if (f_open(&file, "SETTINGS.TOML", FA_READ) != FR_OK) {
        set_failure("Cannot open SETTINGS.TOML");
        return false;
    }
    char text[1024];
    UINT length = 0;
    FRESULT result = f_read(&file, text, sizeof(text), &length);
    f_close(&file);
    if (result != FR_OK || length == sizeof(text) || memchr(text, 0, length)) {
        set_failure("SETTINGS.TOML is unreadable or too large");
        return false;
    }
    text[length] = '\0';
    const char *error;
    if (!parse_settings(text, &settings, &error)) {
        set_failure(error);
        return false;
    }
    return true;
}

static void add_anchor(segment_t *segment, anchor_t point) {
    if (!segment || !segment->open) return;
    if (segment->anchor_count >= MAX_ANCHORS) {
        set_failure("Too many timing anchors for segment");
        return;
    }
    if (segment->anchor_count &&
        segment->anchors[segment->anchor_count - 1].ticks >= point.ticks) return;
    segment->anchors[segment->anchor_count++] = point;
}

static bool open_segment(segment_t *segment, uint64_t first, bool initial) {
    segment->first = first;
    uint64_t end = first + (uint64_t)settings.segment_seconds * SAMPLE_RATE;
    segment->end = end < wanted_end ? end : wanted_end;
    segment->written = segment->anchor_count = 0;

    FRESULT result;
    do {
        unsigned attempt = (unsigned)(session_id & UINT32_MAX);
        snprintf(segment->final, sizeof(segment->final), "%08" PRIX32 "%08" PRIX32 "_%" PRIu32 "_%03u_%04lu.WAV",
                 (uint32_t)(device_id >> 32), (uint32_t)device_id, start_utc, attempt,
                 (unsigned long)segment_number);
        snprintf(segment->partial, sizeof(segment->partial), "%.*s.PART",
                 (int)strlen(segment->final) - 4, segment->final);
        FILINFO info;
        result = f_stat(segment->final, &info);
        if (result == FR_NO_FILE) result = f_open(&segment->file, segment->partial, FA_CREATE_NEW | FA_WRITE);
        else if (result == FR_OK) result = FR_EXIST;

        if (result == FR_EXIST && initial && attempt < 999) {
            ++session_id;
        } else {
            break;
        }
    } while (true);
    if (result != FR_OK) return false;
    segment->open = true;

    uint8_t header[WAV_HEADER_BYTES];
    wav_header(header, 0, 0);
    return write_bytes(&segment->file, header, sizeof(header));
}

static bool flush_pcm(void) {
    if (!staging_count) return true;
    if (!current || !write_bytes(&current->file, staging, staging_count * 2)) {
        staging_count = 0;
        return false;
    }
    current->written += staging_count;
    samples_written += staging_count;
    staging_count = 0;
    return true;
}

static bool close_segment(segment_t *segment, bool complete) {
    if (!segment || !segment->open) return true;
    bool length_ok = !complete || segment->written == segment->end - segment->first;
    uint32_t payload = TIMING_HEADER_BYTES + segment->anchor_count * ANCHOR_BYTES;
    const uint8_t chunk[8] = {'m', 'p', 'p', 's', (uint8_t)payload, (uint8_t)(payload >> 8), 0, 0};
    uint8_t header[WAV_HEADER_BYTES];
    timing_header(header, device_id, session_id, segment->first,
                  complete && length_ok ? 0 : FILE_CAPTURE_FAULT, segment->anchor_count);
    FSIZE_t pcm_end = WAV_HEADER_BYTES + (FSIZE_t)segment->written * 2;
    bool ok = (f_tell(&segment->file) == pcm_end ||
               (f_lseek(&segment->file, pcm_end) == FR_OK && f_truncate(&segment->file) == FR_OK)) &&
              write_bytes(&segment->file, chunk, sizeof(chunk)) &&
              write_bytes(&segment->file, header, TIMING_HEADER_BYTES);

    /* Batch metadata into sectors. Each table is at most 7.3 KiB. */
    for (uint32_t i = 0; ok && i < segment->anchor_count; ) {
        uint32_t j = 0;
        while (i < segment->anchor_count && j + ANCHOR_BYTES <= sizeof(header)) {
            encode_anchor(header + j, &segment->anchors[i++]);
            j += ANCHOR_BYTES;
        }
        ok = write_bytes(&segment->file, header, j);
    }
    wav_header(header, segment->written, sizeof(chunk) + payload);
    ok = ok && f_lseek(&segment->file, 0) == FR_OK &&
         write_bytes(&segment->file, header, sizeof(header));
    FRESULT closed = f_close(&segment->file);
    segment->open = false;
    if (!ok || closed != FR_OK) return false;
    if (f_rename(segment->partial, segment->final) != FR_OK || !length_ok) return false;
    if (complete) {
        samples_bracketed += bracketed_samples(segment->anchors, segment->anchor_count,
                                              segment->first, segment->written);
    }
    return true;
}

static const anchor_t *segment_last_anchor(const segment_t *segment) {
    return segment->anchor_count ? &segment->anchors[segment->anchor_count - 1] : NULL;
}

static void begin_recording(edge_t edge, uint32_t utc) {
    int64_t first = sample_at_or_after(edge.ticks);
    if (first < 0 || (uint64_t)first < (uint64_t)audio_tail * DMA_SAMPLES) {
        set_failure("Start PPS preceded the retained audio");
        return;
    }
    start_utc = utc;
    session_id = (uint64_t)utc << 32;
    wanted_end = (uint64_t)first + (uint64_t)settings.duration_seconds * SAMPLE_RATE;
    pulse_clock = (pulse_clock_t){edge.ticks, utc};
    current = &segments[0];
    if (!open_segment(current, (uint64_t)first, true)) {
        set_failure("Cannot create first WAV segment");
        return;
    }
    if (last_anchor_available) add_anchor(current, last_anchor);
    started = true;
    AudioMoth_setRedLED(true);
}

static void handle_uart(uint32_t ready, uint32_t before_sequence);

static void handle_edges(uint32_t ready, uint32_t uart_ready) {
    while (edge_tail != ready && !failure) {
        edge_t edge = edges[edge_tail % EDGE_QUEUE];
        __DMB();
        ++edge_tail;
        if (marker_head - marker_tail == EDGE_QUEUE) {
            set_failure("PPS marker queue overflow");
            return;
        }
        markers[marker_head++ % EDGE_QUEUE] = (marker_t){sample_at_or_after(edge.ticks), edge.high};

        if (!edge.high) continue;
        /* Apply any RMC received before this edge before predicting its time. */
        handle_uart(uart_ready, edge.sequence);
        if (failure) return;
        uint32_t utc = started ? advance_pulse_clock(&pulse_clock, edge.ticks) :
                                 gps_predict(&gps_time, edge.sequence, edge.ticks);
        recent_pulses[edge.sequence % RECENT_PULSES] = (pulse_t){edge.ticks, edge.sequence, utc};
        if (!started && utc) {
            if (!settings.start_utc || settings.start_utc == utc) begin_recording(edge, utc);
            else if (settings.start_utc < utc) set_failure("Scheduled UTC start has already passed");
        }
    }
}

static void accept_rmc(uint32_t utc, uint32_t sequence) {
    if (!sequence) return;
    pulse_t pulse = recent_pulses[sequence % RECENT_PULSES];
    if (pulse.sequence != sequence || sequence < gps_time.sequence) return;
    if (started && utc != pulse.expected_utc) {
        /* A later RMC may still carry the previous edge number after PPS loss. */
        gps_time.consecutive = 0;
        return;
    }
    if (!gps_label(&gps_time, sequence, pulse.ticks, utc)) return;
    anchor_t anchor = {pulse.ticks, utc, ANCHOR_VALID, sequence};
    last_anchor = anchor;
    last_anchor_available = true;
    ++references;

    if (closing && !segment_ready_to_close(closing->end, 0, segment_last_anchor(closing))) {
        add_anchor(closing, anchor);
    }
    add_anchor(current, anchor);
}

static void handle_uart(uint32_t ready, uint32_t before_sequence) {
    static uint32_t sentence_sequence;
    static char sentence[128];

    while (uart_tail != ready && !failure) {
        uart_byte_t entry = uart_bytes[uart_tail % UART_QUEUE];
        if (entry.sequence >= before_sequence) break;
        __DMB();
        ++uart_tail;
        if (entry.byte == '$') {
            sentence_sequence = entry.sequence;
            sentence[0] = '$';
            sentence_length = 1;
        } else if (sentence_length && (entry.byte == '\n' || entry.byte == '\r')) {
            sentence[sentence_length] = 0;
            uint32_t utc;
            if (parse_rmc_utc(sentence, &utc)) accept_rmc(utc, sentence_sequence);
            sentence_length = 0;
        } else if (sentence_length && sentence_length < sizeof(sentence) - 1 &&
                   entry.byte >= ' ' && entry.byte <= '~') {
            sentence[sentence_length++] = (char)entry.byte;
        } else {
            sentence_length = 0;
        }
    }
}

static void rotate_segment(void) {
    if (!flush_pcm()) {
        set_failure("SD write failed during WAV rollover");
        return;
    }
    if (current->end == wanted_end) {
        /* A one-second last part can finish while the preceding part still
           needs a delayed RMC. Keep both anchor tables live during post-roll. */
        waiting_for_final_anchor = true;
        return;
    }
    if (closing) {
        /* Full parts last at least five seconds, longer than the RMC timeout. */
        set_failure("Previous WAV still pending at rollover");
        return;
    }
    closing = current;

    current = closing == &segments[0] ? &segments[1] : &segments[0];
    ++segment_number;
    if (!open_segment(current, closing->end, false)) {
        set_failure("Cannot create next WAV segment");
        return;
    }
    uint32_t start = closing->anchor_count;
    int64_t boundary = (int64_t)(current->first * SAMPLE_TICKS);
    while (start && closing->anchors[start - 1].ticks > boundary) --start;
    if (start) --start;
    for (; start < closing->anchor_count; ++start) add_anchor(current, closing->anchors[start]);
}

static void consume_block(uint32_t block) {
    const int16_t *samples = audio_slot(block);
    uint64_t first = (uint64_t)block * DMA_SAMPLES;

    for (uint32_t i = 0; i < DMA_SAMPLES && !failure; ) {
        uint64_t index = first + i;
        while (marker_tail != marker_head && markers[marker_tail % EDGE_QUEUE].sample <= (int64_t)index) {
            marker_t marker = markers[marker_tail++ % EDGE_QUEUE];
            if (started && current && marker.sample >= (int64_t)current->first &&
                marker.sample < (int64_t)index) {
                set_failure("PPS event reached the writer after its audio sample");
                return;
            }
            pps_level = marker.high ? INPUT_LEVEL_HIGH : INPUT_LEVEL_LOW;
        }

        uint64_t end = first + DMA_SAMPLES;
        if (marker_tail != marker_head) {
            uint64_t next_marker = (uint64_t)markers[marker_tail % EDGE_QUEUE].sample;
            if (next_marker < end) end = next_marker;
        }
        if (current && !waiting_for_final_anchor && index >= current->end) {
            rotate_segment();
            if (failure) return;
        }
        if (current && index < current->first && end > current->first) end = current->first;
        if (current && !waiting_for_final_anchor && index >= current->first) {
            if (end > current->end) end = current->end;
            uint64_t space = index + WRITE_SAMPLES - staging_count;
            if (end > space) end = space;
            uint32_t count = (uint32_t)(end - index);
            pack_microphones(staging + staging_count, samples + i, count, invert_microphone,
                             pps_level == INPUT_LEVEL_HIGH);
            staging_count += count;
            if (staging_count == WRITE_SAMPLES && !flush_pcm()) set_failure("SD write failed");
        }
        i += (uint32_t)(end - index);
    }
}

int main(void) {
    AudioMoth_initialise();
    if (AudioMoth_getSwitchPosition() == AM_SWITCH_USB) AudioMoth_handleUSB();
    AudioMoth_setBothLED(false);

    bool sd_ok = AudioMoth_enableFileSystem(AM_SD_CARD_HIGH_SPEED);
    if (sd_ok) {
        AudioMoth_restartSDCardClock();
        if (read_settings() && AudioMoth_enableExternalSRAM()) {
            memcpy(&device_id, (const void *)AM_UNIQUE_ID_START_ADDRESS, sizeof(device_id));
            segments[0].anchors = anchor_buffers;
            segments[1].anchors = anchor_buffers + MAX_ANCHORS;
            if (!setup_capture()) set_failure("Sampling clock or ADC warm-up failed");
        } else if (!failure) {
            set_failure("Cannot enable external SRAM");
        }
    } else {
        set_failure("Cannot mount SD card");
    }

    uint32_t started_wait, now;
    AudioMoth_getTime(&started_wait, NULL);
    uint32_t last_audio_head = 0, last_progress_wrap = 0, losses_seen = 0;
    while (!failure && !faults) {
        if (DMA->IF & DMA_IF_ERR) {
            capture_fault(FAULT_DMA);
            break;
        }
        /* PA8 owns EXTI8 during capture, so PD8 switch changes are polled. */
        if (AudioMoth_getSwitchPosition() == AM_SWITCH_USB) {
            set_failure("Recording cancelled by USB switch");
            break;
        }

        /* Snapshot the queues together. TIMER3 publishes edges before DMA
           publishes their samples or UART associates a byte with the edge. */
        __disable_irq();
        uint32_t audio_ready = audio_head, edge_ready = edge_head, uart_ready = uart_head;
        uint32_t losses = uart_loss;
        if (audio_ready > verified_blocks) audio_ready = verified_blocks;
        uint32_t progress_wrap = wraps;
        __DMB();
        __enable_irq();
        /* Compare counters from the same instant, before potentially slow SD I/O. */
        if (audio_ready != last_audio_head) {
            last_audio_head = audio_ready;
            last_progress_wrap = progress_wrap;
        } else if (progress_wrap - last_progress_wrap > 10) {
            set_failure("ADC cadence or DMA stopped producing verified blocks");
            break;
        }
        /* Discard the whole snapshot on loss. A prefix still in the ring
           must not be joined to bytes received after the dropped byte. */
        if (losses != losses_seen) {
            losses_seen = losses;
            uart_tail = uart_ready;
            sentence_length = 0;
            gps_time.consecutive = 0;
        }
        handle_edges(edge_ready, uart_ready);
        handle_uart(uart_ready, UINT32_MAX);
        if (failure || faults) break;
        uint64_t consumed = (uint64_t)audio_tail * DMA_SAMPLES;
        if (closing && segment_ready_to_close(closing->end, consumed, segment_last_anchor(closing))) {
            if (!close_segment(closing, true)) set_failure("Could not finalize WAV");
            closing = NULL;
            if (failure) break;
        }
        if (waiting_for_final_anchor && !closing &&
            segment_ready_to_close(current->end, consumed, segment_last_anchor(current))) {
            if (!close_segment(current, true)) set_failure("Could not finalize last WAV");
            current = NULL;
            break;
        }
        if (audio_tail != audio_ready) {
            consume_block(audio_tail);
            __DMB();
            ++audio_tail;
        } else {
            AudioMoth_feedWatchdog();
            if (audio_ready) {
                AudioMoth_sleep();
            } else {
                AudioMoth_getTime(&now, NULL);
                if (now - started_wait >= 2) set_failure("Audio DMA did not start");
            }
        }

        uint64_t last_reference = last_anchor_available ? (uint64_t)sample_at_or_after(last_anchor.ticks) : 0;
        if (!started && consumed >= last_reference + 120 * (uint64_t)SAMPLE_RATE) {
            set_failure("No validated PPS/NMEA mapping within 120 seconds");
        }
    }

    stop_capture();
    if (faults & FAULT_CADENCE) set_failure("ADC did not complete one conversion per sample trigger");
    if (faults) set_failure("Capture stopped after ADC, DMA, PPS, or buffer error");
    if (sd_ok) {
        bool data_ok = !current || flush_pcm();
        if (current && !close_segment(current, false)) data_ok = false;
        if (closing && !close_segment(closing, false)) data_ok = false;
        if (!data_ok) set_failure("Could not save final WAV data");
        if (samples_bracketed != samples_written) {
            set_failure("Audio saved with gaps in GPS timing");
        }
        if (!status_file(failure ? failure : "Recording complete")) set_failure("Cannot save STATUS.TXT");
        AudioMoth_disableFileSystem();
    }

    AudioMoth_setRedLED(failure != NULL);
    AudioMoth_setGreenLED(failure == NULL);
    while (AudioMoth_getSwitchPosition() != AM_SWITCH_USB) {
        AudioMoth_feedWatchdog();
        AudioMoth_delay(100);
    }
    GPIO_IntConfig(SWITCH_2_GPIOPORT, SWITCH_2_SENSE, true, true, true);
    GPIO_IntClear(1u << SWITCH_2_SENSE);
    NVIC_ClearPendingIRQ(GPIO_EVEN_IRQn);
    NVIC_EnableIRQ(GPIO_EVEN_IRQn);
    AudioMoth_handleUSB();
    return 0;
}
