/**
 * @file    main.cpp
 * @brief   Real-time Heart Rate Estimation for MAX30102 PPG Sensor on ESP32
 *
 * @details Implements a four-stage signal processing pipeline:
 *          1. Baseline detrending via moving-average subtraction
 *          2. Cascaded Median Filter (MF) + Exponential Moving Average (EMA) noise suppression
 *          3. Physiologically-constrained peak detection with prominence thresholding
 *          4. Reliability-based RR interval scoring for robust BPM estimation
 *
 *          Based on the research paper:
 *          "Improving Heart Rate Accuracy in MAX30102 PPG Sensor Through
 *           Optimized Filtering Algorithms"
 *          Nguyen Viet Duc, Le Hoai Dat, Le The Dung — HCMUTE, 2024
 *
 * @hardware  MAX30102 sensor + ESP32 microcontroller
 * @platform  PlatformIO (Espressif32 framework)
 *
 * @author  Nguyen Viet Duc, Le Hoai Dat
 * @date    2024
 * @version 2.0.0
 */

#include <Arduino.h>
#include <Wire.h>
#include "MAX30105.h"        // SparkFun MAX3010x Pulse and Proximity Sensor Library

// ============================================================================
//  COMPILE-TIME CONFIGURATION
// ============================================================================

/** @defgroup SensorConfig Sensor & I2C Configuration */
/** @{ */
static constexpr uint32_t SENSOR_SAMPLE_RATE_HZ = 100U; ///< Hardware sampling rate (Hz)
static constexpr uint32_t I2C_CLK_HZ            = 400000U; ///< Fast-mode I2C clock
static constexpr uint8_t  LED_RED_AMPLITUDE      = 0x0AU; ///< Red LED power (low; unused channel)
/** @} */

/** @defgroup AlgoConfig Algorithm Window & Step Parameters */
/** @{ */
static constexpr uint16_t WINDOW_SIZE  = 300U; ///< Sliding window depth (300 samples @ 100 Hz = 3 s)
static constexpr uint16_t STEP_SIZE    = 20U;  ///< Window advances by this many new samples per update
static constexpr uint32_t IR_MIN_VALID = 50000UL; ///< Minimum IR value to confirm finger contact
/** @} */

/** @defgroup FilterConfig Filter Hyperparameters */
/** @{ */
static constexpr uint8_t  DETREND_HALF_WIN = 10U;   ///< Half-width of detrending moving-average window
static constexpr uint8_t  MF_HALF_WIN      = 2U;    ///< Half-width of Median Filter kernel (kernel = 5)
static constexpr float    EMA_ALPHA        = 0.25f; ///< EMA smoothing coefficient α ∈ (0, 1)
/** @} */

/** @defgroup PeakConfig Peak Detection Thresholds */
/** @{ */
static constexpr float    PROMINENCE_MIN   = 20.0f;  ///< Minimum peak prominence to reject micro-peaks
static constexpr float    RR_MIN_MS        = 250.0f; ///< Minimum valid RR interval (≈ HR < 240 BPM)
static constexpr float    RR_MAX_MS        = 2000.0f;///< Maximum valid RR interval (≈ HR > 30 BPM)
static constexpr float    AMP_RATIO_MIN    = 0.70f;  ///< Amplitude threshold: fraction of window max
/** @} */

/** @defgroup ScoreWeights Reliability Scoring Weights */
/** @{ */
static constexpr int  SCORE_AMPLITUDE    = 3; ///< Points per qualifying peak in amplitude criterion
static constexpr int  SCORE_CONSISTENCY  = 4; ///< Points for passing temporal consistency criterion
static constexpr float CONSISTENCY_BAND  = 0.20f; ///< ±20% tolerance band for RR clustering
/** @} */

// ============================================================================
//  DATA TYPES
// ============================================================================

/**
 * @brief Holds the time-tagged raw sensor samples for the current sliding window.
 */
struct SampleWindow {
    float ir[WINDOW_SIZE];       ///< IR amplitude values (ADC counts)
    float timestamp_ms[WINDOW_SIZE]; ///< Corresponding millis() timestamps (ms)
    uint16_t count;              ///< Number of valid samples currently stored
};

/**
 * @brief Small ring-buffer for incoming samples before the window shift.
 */
struct SampleBatch {
    float ir[STEP_SIZE];
    float timestamp_ms[STEP_SIZE];
    uint8_t count;
};

/**
 * @brief Represents a candidate RR interval between two validated peaks.
 */
struct RRInterval {
    uint16_t peak1_idx; ///< Index (within window) of the earlier peak
    uint16_t peak2_idx; ///< Index (within window) of the later peak
    float    dt_ms;     ///< Duration of the interval (ms)
    int      score;     ///< Composite reliability score [0..10]
};

/**
 * @brief Output of the heart rate estimator.
 */
struct HRResult {
    float bpm;   ///< Estimated heart rate in BPM
    bool  valid; ///< true if the estimate is physiologically plausible
};

// ============================================================================
//  MODULE-LEVEL STATE
// ============================================================================

static MAX30105 g_sensor;

// --- Sliding window & batch accumulator ---
static SampleWindow g_window  = {};
static SampleBatch  g_batch   = {};

// ============================================================================
//  SIGNAL PROCESSING — INTERNAL HELPERS
// ============================================================================

/**
 * @brief Remove slow baseline drift using a symmetric moving-average.
 *
 * For each sample i, the local mean is computed over the half-window
 * [i-DETREND_HALF_WIN, i+DETREND_HALF_WIN] and subtracted.
 *
 * @param[in]  raw  Input signal array of length n
 * @param[out] out  Detrended output (same length)
 * @param[in]  n    Number of samples
 */
static void detrend(const float* raw, float* out, uint16_t n)
{
    for (uint16_t i = 0; i < n; ++i) {
        const uint16_t s = (i > DETREND_HALF_WIN) ? (i - DETREND_HALF_WIN) : 0U;
        const uint16_t e = (i + DETREND_HALF_WIN < n) ? (i + DETREND_HALF_WIN) : (n - 1U);
        float sum = 0.0f;
        for (uint16_t j = s; j <= e; ++j) sum += raw[j];
        out[i] = raw[i] - (sum / static_cast<float>(e - s + 1U));
    }
}

/**
 * @brief Apply a length-5 Median Filter to suppress impulsive artifacts.
 *
 * Edge samples are handled with clamped indexing (boundary replication).
 * Uses insertion sort — suitable for small fixed kernel size on embedded MCUs.
 *
 * @param[in]  sig  Input signal
 * @param[out] out  Median-filtered output
 * @param[in]  n    Number of samples
 */
static void median_filter(const float* sig, float* out, uint16_t n)
{
    static constexpr uint8_t K = 2U * MF_HALF_WIN + 1U; // kernel size = 5

    for (uint16_t i = 0; i < n; ++i) {
        float win[K];
        for (uint8_t k = 0; k < K; ++k) {
            const int16_t idx = static_cast<int16_t>(i) - static_cast<int16_t>(MF_HALF_WIN) + k;
            const uint16_t clamped = static_cast<uint16_t>(
                (idx < 0) ? 0 : (idx >= n ? n - 1 : idx)
            );
            win[k] = sig[clamped];
        }
        // Insertion sort on the 5-element window
        for (uint8_t a = 1; a < K; ++a) {
            float key = win[a];
            int8_t b = static_cast<int8_t>(a) - 1;
            while (b >= 0 && win[b] > key) {
                win[b + 1] = win[b];
                --b;
            }
            win[b + 1] = key;
        }
        out[i] = win[MF_HALF_WIN]; // median = middle element
    }
}

/**
 * @brief Apply an Exponential Moving Average to smooth high-frequency noise.
 *
 * Causal first-order IIR: EMA[n] = α·x[n] + (1−α)·EMA[n−1]
 *
 * @param[in]  sig  Input signal
 * @param[out] out  Smoothed output
 * @param[in]  n    Number of samples
 */
static void ema_filter(const float* sig, float* out, uint16_t n)
{
    out[0] = sig[0];
    for (uint16_t i = 1; i < n; ++i) {
        out[i] = EMA_ALPHA * sig[i] + (1.0f - EMA_ALPHA) * out[i - 1];
    }
}

/**
 * @brief Detect local maxima that pass a prominence threshold.
 *
 * A sample at index i is a candidate if it strictly exceeds its immediate
 * neighbors AND its prominence (minimum drop to any higher peak) is ≥ PROMINENCE_MIN.
 *
 * @param[in]  sig       Filtered signal
 * @param[in]  n         Number of samples
 * @param[out] peaks_out Output array of peak indices (caller provides buffer)
 * @return               Number of peaks found
 */
static uint16_t find_peaks(const float* sig, uint16_t n, uint16_t* peaks_out)
{
    uint16_t count = 0U;

    for (uint16_t i = 1U; i < n - 1U; ++i) {
        if (sig[i] <= sig[i - 1U] || sig[i] <= sig[i + 1U]) continue;

        // Compute left and right valley depths
        float left_min  = sig[i];
        float right_min = sig[i];
        for (int16_t j = static_cast<int16_t>(i) - 1; j >= 0 && sig[j] <= sig[i]; --j)
            if (sig[j] < left_min) left_min = sig[j];
        for (uint16_t j = i + 1U; j < n && sig[j] <= sig[i]; ++j)
            if (sig[j] < right_min) right_min = sig[j];

        const float prominence = sig[i] - ((left_min > right_min) ? left_min : right_min);
        if (prominence >= PROMINENCE_MIN) {
            peaks_out[count++] = i;
        }
    }
    return count;
}

/**
 * @brief Resolve conflicts, score RR intervals, and compute the final HR.
 *
 * Steps:
 *  1. Drop any peak pair whose RR < RR_MIN_MS (keep the higher-amplitude peak).
 *  2. Build RR interval list, discarding intervals > RR_MAX_MS.
 *  3. Score each interval with:
 *       - Amplitude criterion: +SCORE_AMPLITUDE per bounding peak ≥ AMP_RATIO_MIN × Amax
 *       - Temporal consistency: +SCORE_CONSISTENCY if interval belongs to the dominant cluster
 *  4. Retain only intervals with the maximum composite score.
 *  5. Return HR = 60 000 / mean(selected RR intervals).
 *
 * @param[in]  peaks    Array of validated peak indices
 * @param[in]  p_count  Number of peaks
 * @param[in]  sig      Filtered signal (for amplitude lookup)
 * @param[in]  t_ms     Timestamp array aligned with sig
 * @return              HRResult with bpm and validity flag
 */
static HRResult compute_heart_rate(
    const uint16_t* peaks,
    uint16_t        p_count,
    const float*    sig,
    const float*    t_ms)
{
    if (p_count < 2U) return {0.0f, false};

    // ---- Stage 1: Conflict resolution (RR < RR_MIN_MS) ----
    uint16_t ref[WINDOW_SIZE];
    uint16_t r_cnt = p_count;
    for (uint16_t i = 0; i < p_count; ++i) ref[i] = peaks[i];

    uint16_t idx = 0U;
    while (idx < r_cnt - 1U) {
        if (t_ms[ref[idx + 1U]] - t_ms[ref[idx]] < RR_MIN_MS) {
            // Keep the higher-amplitude peak, drop the other
            const uint16_t drop = (sig[ref[idx]] >= sig[ref[idx + 1U]]) ? (idx + 1U) : idx;
            for (uint16_t j = drop; j < r_cnt - 1U; ++j) ref[j] = ref[j + 1U];
            --r_cnt;
        } else {
            ++idx;
        }
    }

    // ---- Stage 2: Build RR interval list & determine Amax ----
    RRInterval rr_list[WINDOW_SIZE];
    uint16_t   rr_cnt = 0U;
    float      a_max  = 0.0f;

    for (uint16_t i = 0; i < r_cnt; ++i) {
        if (sig[ref[i]] > a_max) a_max = sig[ref[i]];
    }

    for (uint16_t i = 0; i < r_cnt - 1U; ++i) {
        const float dt = t_ms[ref[i + 1U]] - t_ms[ref[i]];
        if (dt <= RR_MAX_MS) {
            rr_list[rr_cnt] = {ref[i], ref[i + 1U], dt, 0};

            // Amplitude criterion — evaluated here to avoid a second pass
            if (sig[ref[i]]       >= AMP_RATIO_MIN * a_max) rr_list[rr_cnt].score += SCORE_AMPLITUDE;
            if (sig[ref[i + 1U]]  >= AMP_RATIO_MIN * a_max) rr_list[rr_cnt].score += SCORE_AMPLITUDE;

            ++rr_cnt;
        }
    }

    if (rr_cnt == 0U) return {0.0f, false};

    // ---- Stage 3: Temporal consistency — identify dominant cluster ----
    uint16_t max_neighbors   = 0U;
    float    dominant_rr_ms  = 0.0f;

    for (uint16_t i = 0; i < rr_cnt; ++i) {
        uint16_t n_count = 0U;
        for (uint16_t j = 0; j < rr_cnt; ++j) {
            if (rr_list[j].dt_ms >= rr_list[i].dt_ms * (1.0f - CONSISTENCY_BAND) &&
                rr_list[j].dt_ms <= rr_list[i].dt_ms * (1.0f + CONSISTENCY_BAND)) {
                ++n_count;
            }
        }
        if (n_count > max_neighbors) {
            max_neighbors  = n_count;
            dominant_rr_ms = rr_list[i].dt_ms;
        }
    }

    // Apply consistency score
    for (uint16_t i = 0; i < rr_cnt; ++i) {
        if (rr_list[i].dt_ms >= dominant_rr_ms * (1.0f - CONSISTENCY_BAND) &&
            rr_list[i].dt_ms <= dominant_rr_ms * (1.0f + CONSISTENCY_BAND)) {
            rr_list[i].score += SCORE_CONSISTENCY;
        }
    }

    // ---- Stage 4: Select highest-scoring intervals ----
    int max_score = 0;
    for (uint16_t i = 0; i < rr_cnt; ++i) {
        if (rr_list[i].score > max_score) max_score = rr_list[i].score;
    }

    float    sum_rr  = 0.0f;
    uint16_t kept    = 0U;
    for (uint16_t i = 0; i < rr_cnt; ++i) {
        if (rr_list[i].score == max_score) {
            sum_rr += rr_list[i].dt_ms;
            ++kept;
        }
    }

    return {60000.0f / (sum_rr / static_cast<float>(kept)), true};
}

// ============================================================================
//  WINDOW MANAGEMENT
// ============================================================================

/**
 * @brief Shift the sliding window left by STEP_SIZE and append new batch.
 *
 * The oldest STEP_SIZE samples are discarded.  The STEP_SIZE new samples
 * from g_batch are appended at the tail.
 */
static void advance_window()
{
    // Shift existing data left
    for (uint16_t i = 0U; i < WINDOW_SIZE - STEP_SIZE; ++i) {
        g_window.ir[i]           = g_window.ir[i + STEP_SIZE];
        g_window.timestamp_ms[i] = g_window.timestamp_ms[i + STEP_SIZE];
    }
    // Append new batch
    for (uint16_t i = 0U; i < STEP_SIZE; ++i) {
        g_window.ir[WINDOW_SIZE - STEP_SIZE + i]           = g_batch.ir[i];
        g_window.timestamp_ms[WINDOW_SIZE - STEP_SIZE + i] = g_batch.timestamp_ms[i];
    }
}

/**
 * @brief Run the full signal processing pipeline on the current window.
 * @return HRResult from compute_heart_rate()
 */
static HRResult run_pipeline()
{
    static float     detrended[WINDOW_SIZE];
    static float     mf_out[WINDOW_SIZE];
    static float     ema_out[WINDOW_SIZE];
    static uint16_t  peaks[WINDOW_SIZE];

    detrend      (g_window.ir, detrended, WINDOW_SIZE);
    median_filter(detrended,   mf_out,    WINDOW_SIZE);
    ema_filter   (mf_out,      ema_out,   WINDOW_SIZE);

    const uint16_t p_cnt = find_peaks(ema_out, WINDOW_SIZE, peaks);
    return compute_heart_rate(peaks, p_cnt, ema_out, g_window.timestamp_ms);
}

// ============================================================================
//  ARDUINO ENTRY POINTS
// ============================================================================

void setup()
{
    Serial.begin(115200);
    while (!Serial) { /* Wait for USB CDC on native-USB boards */ }

    Wire.begin();
    if (!g_sensor.begin(Wire, I2C_CLK_HZ)) {
        Serial.println("[ERROR] MAX30102 not detected — check wiring and I2C address.");
        while (true) { delay(1000); }
    }

    g_sensor.setup();
    g_sensor.setPulseAmplitudeRed(LED_RED_AMPLITUDE);
    g_sensor.setPulseAmplitudeGreen(0x00); // Green LED off — not used

    Serial.println("=======================================================");
    Serial.println(" MAX30102 Heart Rate Estimator — v2.0.0");
    Serial.println(" Pipeline: Detrend → MF → EMA → Peak Detection → Score");
    Serial.println("=======================================================");
    Serial.println("HR_BPM");
}

void loop()
{
    const long    ir_raw = g_sensor.getIR();
    const uint32_t now   = millis();

    // ---- Finger contact guard ----
    if (static_cast<uint32_t>(ir_raw) < IR_MIN_VALID) {
        // Reset accumulators silently on finger removal
        g_window.count = 0U;
        g_batch.count  = 0U;
        return;
    }

    // ---- Accumulate samples into sliding window ----
    if (g_window.count < WINDOW_SIZE) {
        // Fill initial window
        g_window.ir[g_window.count]           = static_cast<float>(ir_raw);
        g_window.timestamp_ms[g_window.count] = static_cast<float>(now);
        ++g_window.count;
    } else {
        // Accumulate into step batch
        g_batch.ir[g_batch.count]           = static_cast<float>(ir_raw);
        g_batch.timestamp_ms[g_batch.count] = static_cast<float>(now);
        ++g_batch.count;

        if (g_batch.count == STEP_SIZE) {
            advance_window();
            g_batch.count = 0U;

            const HRResult result = run_pipeline();

            // ---- Serial output (compatible with Arduino Serial Plotter) ----
            if (result.valid) {
                Serial.println(result.bpm, 1);
            } else {
                Serial.println("--"); // Insufficient data for a valid estimate
            }
        }
    }
}