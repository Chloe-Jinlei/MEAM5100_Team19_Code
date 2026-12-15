// beacon_s3.h - IR beacon detection, moved from the Lab 4 ESP32-C3 (beacon.h) to the ESP32-S3
//
// Same circuit as Lab 4 (Lab4/4.2/Lab4_2_EC3/full_circuit.png), one dual op-amp:
//   left  phototransistor -> U1A (pins 1-3) -> S3 GPIO4 (ADC1_CH3)
//   right phototransistor -> U1B (pins 5-7) -> S3 GPIO5 (ADC1_CH4)
//   circuit + rail -> S3 3V3, circuit - rail -> S3 GND (3.3 V ONLY: the op-amp output must never exceed 3.3 V)
//
// Changes from the C3 version (detector logic is unchanged):
//   - pins G0/G1 -> GPIO4/GPIO5. Must stay on ADC1 (GPIO1-10): ADC2 cannot be used while WiFi is on.
//     Not GPIO9 (dead on our S3), GPIO3 (strapping).
//   - [EC3REF 2026-12-08] detector thresholds (SIGNAL_MIN_PP 150, HYST_MIN 30, deadband / resume
//     from beacon_face.h) are back to exactly the Lab4_2_EC3_SmoothRefine_MobileUI beacon.h values.
//   - Serial0 -> Serial, RGB LED pin 2 -> 48 (S3 DevKitC v1.0; 38 on v1.1; -1 = no LED).
//   - IMPORTANT: ADC1 is owned by the DMA from now on. Do NOT call analogRead() on any GPIO1-10 pin
//     (FSR etc.); add such a pin to the DMA pattern in beaconBegin() instead.
// Both outputs idle at Vref ~1.65 V. Per side:
//   amplitude (peak-to-peak)  -> which side sees the beacon more strongly
//   time between rising edges -> 25 Hz or 662 Hz (same idea as Lab 2.4.2)
//
// Sampling: the ADC runs in continuous (DMA) mode at a fixed 10 ksample/s per side, so
// the web server or Wi-Fi can never pause it. A FreeRTOS task (beaconTask) reads the DMA
// blocks and runs the detector. Edge times come from the sample index (100 us per
// sample per side), not from micros(), so they stay exact even if the task runs late.
// Call beaconBegin() once in setup(); read the result anywhere with readBeacon().
//
// On-board RGB LED (BEACON_RGB_PIN):
//   colour  red = 25 Hz, green = 662 Hz, blue = light seen but frequency unknown,
//           short dim white flash once per second = nothing seen
//   blink   fast = LEFT, slow = RIGHT; violet = clipped / direction indeterminate.
//   SOLID YELLOW overrides all of the above = robot locked (Top Hat benched / no Top Hat link).
#pragma once
#include <Arduino.h>
#include <esp_adc/adc_continuous.h>
#include "beacon_face.h"  // [EC3REF] deadband / resume come from the controller, as in Lab4_2_EC3 beacon.h

// ---------------- pins ----------------
#define IR_LEFT_PIN    4      // GPIO4 <- U1 pin 1 (left receiver)
#define IR_RIGHT_PIN   5      // GPIO5 <- U1 pin 7 (right receiver)
#define BEACON_RGB_PIN 48     // on-board RGB LED: 48 on DevKitC-1 v1.0, 38 on v1.1, -1 = none
#define BEACON_LED_COLOURS 0  // 2026-12-05: team turned the beacon colours off; LED = yellow when locked, else off

// ---------------- sampling ----------------
#define ADC_TOTAL_HZ       20000  // both pins together: 10 ksample/s per side
#define SAMPLE_US          (1000000UL * 2 / ADC_TOTAL_HZ)  // 100 us between samples of one side
#define ADC_READ_BYTES     512    // 128 conversions = 6.4 ms per read

// ---------------- tuning ----------------
#define BEACON_WINDOW_MS   50     // amplitude window; longer than one 25 Hz period (40 ms)
#define ADC_FULL_MV        3100   // S3, 12 dB: nominal full scale (C3 was 2500)
#define SIGNAL_MIN_PP      150    // [EC3REF] same raw ADC counts as Lab4_2_EC3 beacon.h; below this a side's frequency is not judged
#define HYST_MIN           30     // [EC3REF] same raw ADC counts as Lab4_2_EC3 beacon.h; smallest edge-detect hysteresis
#define FREQ_HOLD_MS       200    // a frequency stays "detected" this long after its last match
#define ALIGN_DEADBAND     BeaconFaceController::STOP_ERROR    // [EC3REF] as in Lab4_2_EC3 beacon.h
#define ALIGN_RESUME       BeaconFaceController::RESUME_ERROR  // [EC3REF] as in Lab4_2_EC3 beacon.h
#define RIGHT_GAIN         1.0f   // RE-CALIBRATE on the robot: beacon straight ahead ~500 mm, set to L pp / R pp
#define LEFT_BLINK_HZ      10     // must divide 500
#define RIGHT_BLINK_HZ     1
#define BEACON_PRINT_MS    500

// Accepted rising-edge periods in microseconds
#define P25_MIN_US   35200UL   // 25 Hz: 40 ms +/- 12 %
#define P25_MAX_US   44800UL
#define P662_MIN_US  1300UL    // 662 Hz: 1.51 ms (about 15 samples)
#define P662_MAX_US  1750UL

// Detect sustained contact with either ADC rail; a single noisy sample is insufficient.
#define ADC_RAIL_MARGIN 16
#define CLIP_MIN_PERMILLE 20

enum BeaconFreq : uint8_t { BEACON_NONE, BEACON_UNKNOWN, BEACON_25HZ, BEACON_662HZ };

const char* beaconFreqName(BeaconFreq f)
{
    static const char* names[] = {"none", "unknown", "25Hz", "662Hz"};
    return names[f];
}

// Result shared with loop() and the web page.
struct BeaconState
{
    BeaconFreq freq = BEACON_NONE;  // BEACON_25HZ / BEACON_662HZ = beacon identified
    int8_t side = 0;                // -1 = beacon on the left, 0 = facing (or none), +1 = right
    int8_t lastSeenSide = 1;        // side it was on when last identified: the way to search
    float err = 0.0f;               // -1 (all left) .. +1 (all right)
    uint16_t leftPpMv = 0;
    uint16_t rightPpMv = 0;
    uint16_t leftPp = 0, rightPp = 0;  // raw ADC counts; not calibrated millivolts
    uint16_t leftClipPermille = 0, rightClipPermille = 0;
    bool leftClipped = false, rightClipped = false;
    bool dcClipped = false, conflict = false, dataValid = false;
    uint32_t sequence = 0;
    uint32_t updatedAt = 0;         // millis() of the last update; stops updating if the ADC stalls
};

struct IrChannel
{
    adc_channel_t adcChannel;
    int lo = 4095, hi = 0;          // min / max of the window being collected
    uint16_t samples = 0, railSamples = 0, clipPermille = 0;
    bool clipped = false, dcClipped = false, validWindow = false;
    int pp = 0;                     // peak-to-peak of the last finished window
    int mid = 2048, hyst = HYST_MIN;
    bool high = false;              // present state of the hysteresis comparator
    bool edgeValid = false;         // false after a gap in the data: next period is not timed
    uint32_t lastRiseUs = 0;
    uint8_t n25 = 0, n662 = 0;      // consecutive periods matching each frequency
    uint32_t seen25Ms = 0, seen662Ms = 0;
};

static IrChannel irLeft, irRight;
static BeaconState beaconState;     // written only by beaconTask
static portMUX_TYPE beaconMux = portMUX_INITIALIZER_UNLOCKED;
static adc_continuous_handle_t beaconAdc = nullptr;
static volatile bool beaconOverflow = false;
static uint32_t beaconShownColor = 0xFFFFFFFF;
static volatile bool rgbLocked = false;   // set by loop(): true = motion locked, LED shows solid yellow
// [EC3REF] right-channel gain used by the detector (err / side). On the C3 the detector and Auto Face both
// used RIGHT_GAIN; here beacon_auto.h sets this to its saved gain so the web page, LED and Auto Face agree.
static volatile float beaconRightGain = RIGHT_GAIN;

// Safe to call from any task.
BeaconState readBeacon()
{
    portENTER_CRITICAL(&beaconMux);
    const BeaconState snapshot = beaconState;
    portEXIT_CRITICAL(&beaconMux);
    return snapshot;
}

static int beaconMv(int raw)
{
    return (int)((uint32_t)raw * ADC_FULL_MV / 4095);  // nominal S3 scale ONLY (not calibrated)
}

// One ADC sample taken at sample time tUs.
static void sampleChannel(IrChannel& c, int v, uint32_t tUs)
{
    ++c.samples;
    if (v <= ADC_RAIL_MARGIN || v >= 4095 - ADC_RAIL_MARGIN) ++c.railSamples;
    if (v < c.lo) c.lo = v;
    if (v > c.hi) c.hi = v;

    if (!c.high && v > c.mid + c.hyst)
    {
        c.high = true;
        const uint32_t period = tUs - c.lastRiseUs;
        const bool timed = c.edgeValid;
        c.lastRiseUs = tUs;
        c.edgeValid = true;
        if (!timed || c.pp < SIGNAL_MIN_PP) return;  // no previous edge, or too weak to judge

        if (period >= P25_MIN_US && period <= P25_MAX_US)
        {
            c.n662 = 0;
            if (c.n25 < 3) c.n25++;
            if (c.n25 == 3) c.seen25Ms = millis();    // three periods in a row
        }
        else if (period >= P662_MIN_US && period <= P662_MAX_US)
        {
            c.n25 = 0;
            if (c.n662 < 5) c.n662++;
            if (c.n662 == 5) c.seen662Ms = millis();  // five periods in a row
        }
        else
        {
            c.n25 = 0;
            c.n662 = 0;
        }
    }
    else if (c.high && v < c.mid - c.hyst)
    {
        c.high = false;
    }
}

// Samples were lost: do not time a period across the gap.
static void dropEdges(IrChannel& c)
{
    c.edgeValid = false;
    c.n25 = 0;
    c.n662 = 0;
    c.seen25Ms = c.seen662Ms = 0;
    c.pp = 0;
    c.lo = 4095;
    c.hi = 0;
    c.samples = c.railSamples = 0;
    c.high = false;
}

static void finishWindow(IrChannel& c)
{
    c.validWindow = c.samples >= (BEACON_WINDOW_MS * 1000UL / SAMPLE_US) * 9 / 10;
    c.pp = c.hi >= c.lo ? c.hi - c.lo : 0;
    c.clipPermille = c.samples ? (uint32_t)c.railSamples * 1000 / c.samples : 0;
    c.clipped = c.pp >= SIGNAL_MIN_PP &&
                (c.clipPermille >= CLIP_MIN_PERMILLE || c.pp >= 3890);
    c.dcClipped = c.pp < SIGNAL_MIN_PP && c.clipPermille >= 900;
    c.samples = c.railSamples = 0;
    if (c.hi >= c.lo) c.mid = (c.hi + c.lo) / 2;
    c.hyst = max(HYST_MIN, c.pp / 4);
    c.lo = 4095;
    c.hi = 0;
}

static BeaconFreq channelFreq(const IrChannel& c, uint32_t nowMs)
{
    if (!c.validWindow || c.pp < SIGNAL_MIN_PP) return BEACON_NONE;
    const bool has25 = c.seen25Ms && nowMs - c.seen25Ms < FREQ_HOLD_MS;
    const bool has662 = c.seen662Ms && nowMs - c.seen662Ms < FREQ_HOLD_MS;
    if (has25 && has662) return c.seen25Ms > c.seen662Ms ? BEACON_25HZ : BEACON_662HZ;
    if (has25) return BEACON_25HZ;
    if (has662) return BEACON_662HZ;
    return c.pp >= SIGNAL_MIN_PP ? BEACON_UNKNOWN : BEACON_NONE;
}

static bool identified(BeaconFreq f)
{
    return f == BEACON_25HZ || f == BEACON_662HZ;
}

static void showColor(uint8_t r, uint8_t g, uint8_t b)
{
    const uint32_t color = ((uint32_t)r << 16) | ((uint32_t)g << 8) | b;
    if (BEACON_RGB_PIN < 0 || color == beaconShownColor) return;
    beaconShownColor = color;
    rgbLedWrite(BEACON_RGB_PIN, r, g, b);
}

// Colour = frequency, blink rate = side. Called after every DMA block (6.4 ms).
static void updateBeaconLed(uint32_t nowMs)
{
    if (rgbLocked) { showColor(60, 40, 0); return; }   // locked beats the beacon colours
    if (!BEACON_LED_COLOURS) { showColor(0, 0, 0); return; }
    const BeaconFreq f = beaconState.freq;
    const int side = beaconState.side;
    bool on = true;
    if (side == -1) on = (nowMs / (500 / LEFT_BLINK_HZ)) % 2;
    else if (side == 1) on = (nowMs / (500 / RIGHT_BLINK_HZ)) % 2;

    if (f == BEACON_NONE)
    {
        if (nowMs % 1000 < 60) showColor(8, 8, 8); else showColor(0, 0, 0);
    }
    else if (beaconState.dcClipped || beaconState.leftClipped || beaconState.rightClipped)
        showColor(30, 0, 30);
    else if (!on) showColor(0, 0, 0);
    else if (f == BEACON_25HZ) showColor(60, 0, 0);
    else if (f == BEACON_662HZ) showColor(0, 60, 0);
    else showColor(0, 0, 60);
}

// Every BEACON_WINDOW_MS of samples: decide frequency and side, publish the result.
static void finishBeaconWindow()
{
    static uint32_t printMs = 0;
    const uint32_t nowMs = millis();
    finishWindow(irLeft);
    finishWindow(irRight);

    const BeaconFreq fl = channelFreq(irLeft, nowMs);
    const BeaconFreq fr = channelFreq(irRight, nowMs);
    BeaconState next = beaconState;
    next.conflict = identified(fl) && identified(fr) && fl != fr;
    next.freq = next.conflict ? BEACON_UNKNOWN : identified(fl) ? fl :
                identified(fr) ? fr : (fl == BEACON_UNKNOWN || fr == BEACON_UNKNOWN) ?
                BEACON_UNKNOWN : BEACON_NONE;
    next.dataValid = irLeft.validWindow && irRight.validWindow;
    next.leftPp = irLeft.pp;
    next.rightPp = irRight.pp;
    next.leftClipPermille = irLeft.clipPermille;
    next.rightClipPermille = irRight.clipPermille;
    next.leftClipped = irLeft.clipped;
    next.rightClipped = irRight.clipped;
    next.dcClipped = irLeft.dcClipped || irRight.dcClipped;
    ++next.sequence;

    const float l = static_cast<float>(irLeft.pp);
    const float r = irRight.pp * beaconRightGain;   // [EC3REF] same gain as Auto Face
    next.err = (l + r) > 0 ? (r - l) / (l + r) : 0.0f;

    // Hysteresis: stop inside ALIGN_DEADBAND, start again only beyond ALIGN_RESUME.
    next.side = 0;
    if (identified(next.freq) && !next.conflict && next.dataValid &&
        !next.leftClipped && !next.rightClipped)
    {
        const float band = beaconState.side == 0 ? ALIGN_RESUME : ALIGN_DEADBAND;
        if (next.err > band) next.side = 1;
        else if (next.err < -band) next.side = -1;
        if (next.side != 0) next.lastSeenSide = next.side;
    }
    next.leftPpMv = beaconMv(irLeft.pp);
    next.rightPpMv = beaconMv(irRight.pp);
    next.updatedAt = nowMs;

    portENTER_CRITICAL(&beaconMux);
    beaconState = next;
    portEXIT_CRITICAL(&beaconMux);

    if (nowMs - printMs >= BEACON_PRINT_MS)
    {
        printMs = nowMs;
        extern volatile bool serialQuietLogs;
        if (!serialQuietLogs)
        {
            Serial.printf("BEACON raw pp L=%u R=%u | clip L=%u/1000 R=%u/1000 | %s/%s | err=%+.3f valid=%d conflict=%d\n",
                           next.leftPp, next.rightPp, next.leftClipPermille, next.rightClipPermille,
                           beaconFreqName(fl), beaconFreqName(fr), next.err, next.dataValid, next.conflict);
        }
    }
}

static bool IRAM_ATTR onBeaconAdcOverflow(adc_continuous_handle_t, const adc_continuous_evt_data_t*, void*)
{
    beaconOverflow = true;
    return false;
}

static void beaconTask(void*)
{
    static uint8_t buf[ADC_READ_BYTES] __attribute__((aligned(4)));
    uint32_t leftUs = 0, rightUs = 0, windowUs = 0;  // sample clocks, 100 us per sample

    for (;;)
    {
        uint32_t got = 0;
        const esp_err_t e = adc_continuous_read(beaconAdc, buf, sizeof(buf), &got, 50);
        if (beaconOverflow)
        {
            beaconOverflow = false;
            dropEdges(irLeft);
            dropEdges(irRight);
        }
        if (e == ESP_OK)
        {
            for (uint32_t i = 0; i + SOC_ADC_DIGI_RESULT_BYTES <= got; i += SOC_ADC_DIGI_RESULT_BYTES)
            {
                const adc_digi_output_data_t* d = reinterpret_cast<const adc_digi_output_data_t*>(buf + i);
                if (d->type2.unit != 0) continue;
                if (d->type2.channel == irLeft.adcChannel)
                {
                    leftUs += SAMPLE_US;
                    sampleChannel(irLeft, d->type2.data, leftUs);
                }
                else if (d->type2.channel == irRight.adcChannel)
                {
                    rightUs += SAMPLE_US;
                    sampleChannel(irRight, d->type2.data, rightUs);
                    if (rightUs - windowUs >= BEACON_WINDOW_MS * 1000UL)
                    {
                        windowUs = rightUs;
                        finishBeaconWindow();
                    }
                }
            }
        }
        // A read that fails at once (not a 50 ms timeout) must not spin: this task outranks loop()
        // on core 1, so a tight loop here would stop the web server.
        if (e != ESP_OK && e != ESP_ERR_TIMEOUT) vTaskDelay(pdMS_TO_TICKS(10));
        // On a timeout nothing is published, so readBeacon().updatedAt goes stale and the
        // web page shows the beacon as stale.
        updateBeaconLed(millis());
    }
}

// Starts the ADC and the detector task. Returns false if the hardware setup failed.
bool beaconBegin()
{
    showColor(0, 0, 0);
    adc_unit_t unit;
    if (adc_continuous_io_to_channel(IR_LEFT_PIN, &unit, &irLeft.adcChannel) != ESP_OK || unit != ADC_UNIT_1)
        return false;
    if (adc_continuous_io_to_channel(IR_RIGHT_PIN, &unit, &irRight.adcChannel) != ESP_OK || unit != ADC_UNIT_1)
        return false;

    adc_continuous_handle_cfg_t handleCfg = {};
    handleCfg.max_store_buf_size = 8192;  // ~100 ms of conversions buffered
    handleCfg.conv_frame_size = ADC_READ_BYTES;
    if (adc_continuous_new_handle(&handleCfg, &beaconAdc) != ESP_OK) return false;

    adc_digi_pattern_config_t pattern[2] = {};
    const adc_channel_t channels[2] = {irLeft.adcChannel, irRight.adcChannel};
    for (int i = 0; i < 2; i++)
    {
        pattern[i].atten = ADC_ATTEN_DB_12;  // ESP32-S3 nominal ADC range is ~0-3.1 V
        pattern[i].channel = channels[i];
        pattern[i].unit = ADC_UNIT_1;
        pattern[i].bit_width = ADC_BITWIDTH_12;
    }
    adc_continuous_config_t cfg = {};
    cfg.sample_freq_hz = ADC_TOTAL_HZ;
    cfg.conv_mode = ADC_CONV_SINGLE_UNIT_1;
    cfg.format = ADC_DIGI_OUTPUT_FORMAT_TYPE2;
    cfg.pattern_num = 2;
    cfg.adc_pattern = pattern;

    adc_continuous_evt_cbs_t callbacks = {};
    callbacks.on_pool_ovf = onBeaconAdcOverflow;
    if (adc_continuous_config(beaconAdc, &cfg) != ESP_OK ||
        adc_continuous_register_event_callbacks(beaconAdc, &callbacks, nullptr) != ESP_OK ||
        adc_continuous_start(beaconAdc) != ESP_OK)
        return false;

    // Priority 3, on core 1 with loop() (priority 1); WiFi stays on core 0. It sleeps while waiting for DMA.
    return xTaskCreatePinnedToCore(beaconTask, "beacon", 4096, nullptr, 3, nullptr, 1) == pdPASS;
}
