#include "driver/i2s.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_rom_gpio.h"
#include "freertos/task.h"
#include "hal/clk_tree_ll.h"
#include "hal/efuse_ll.h"
#include "sdkconfig.h"
#include "soc/chip_revision.h"
#include "soc/gpio_struct.h"
#include "soc/io_mux_reg.h"
#include "soc/rtc_cntl_reg.h"
#include "soc/rtc.h"
#include "soc/soc.h"
#include "esp_private/rtc_clk.h"
#include "esp32/rom/rtc.h"
#include "freertos/FreeRTOS.h"
#include <math.h>
#include <stdint.h>
#include <string.h>
#include "fm_tx.h"

#define FM_CARRIER_HZ           98500000UL
#define MAX_DEV_HZ              40000UL
#define FM_OUTPUT_SR_HZ         12500U
#define FM_AUDIO_FIFO_SAMPLES   16384U
#define FM_AUDIO_GAIN_Q8        384
#define FM_AUDIO_LIMIT          24000
#define FM_OUTPUT_MAKEUP_Q8     320
#define FM_AUDIO_FADE_STEP      256
#define FM_PREFILL_SAMPLES      1024
#define FM_LPF_CUTOFF_HZ        4500.0
#define FM_PREEMPHASIS_Q15      7373
#define FM_OUTPUT_SLEW_LIMIT    65535
#define FM_COMP_TARGET_LEVEL    18000
#define FM_COMP_FLOOR_LEVEL     1400
#define FM_COMP_MAX_GAIN_Q12    4096
#define FM_COMP_MIN_GAIN_Q12    4096
#define FM_COMP_ATTACK_SHIFT    4
#define FM_COMP_RELEASE_SHIFT   9
#define FM_COMP_GAIN_SMOOTH     4
#define FM_NOISE_GATE_LEVEL     0

// Supported direct clock-output antenna routes on original ESP32:
// GPIO1/TX0  -> U0TXD / CLK_OUT3
// GPIO0      -> GPIO0 / CLK_OUT1
#define FM_OUTPUT_GPIO               GPIO_NUM_1
#define FM_OUTPUT_GPIO_NAME          "GPIO1/TX0"
#define FM_OUTPUT_ROUTE_MUX          PERIPHS_IO_MUX_U0TXD_U
#define FM_OUTPUT_ROUTE_FUNC         FUNC_U0TXD_CLK_OUT3
#define FM_OUTPUT_UNROUTE_FUNC       FUNC_U0TXD_U0TXD
#define FM_OUTPUT_APPLY_CLK_ROUTE()  REG_SET_FIELD(PIN_CTRL, CLK_OUT3, 6)

#if !CONFIG_IDF_TARGET_ESP32
    #error "This project requires an original ESP32 with APLL support."
#endif

typedef struct {
    uint32_t sample_rate_hz;
    uint8_t channels;
    uint32_t emit_accum;
    int32_t dc_prev_x;
    int32_t dc_prev_y;
    int32_t lpf1_y;
    int32_t lpf2_y;
    int32_t lpf3_y;
    uint16_t lpf_alpha_q15;
    int16_t interp_prev;
    int16_t preemph_prev;
    int16_t output_prev;
    int32_t comp_env;
    int32_t comp_gain_q12;
    bool interp_ready;
} fm_input_state_t;

static fm_apll_cfg_t g_apll;
static fm_input_state_t g_input = {
    .sample_rate_hz = 44100,
    .channels = 2,
};
static int16_t g_audio_fifo[FM_AUDIO_FIFO_SAMPLES];
static volatile uint32_t g_fifo_read_idx;
static volatile uint32_t g_fifo_write_idx;
static volatile uint32_t g_fifo_count;
static volatile bool g_output_enabled;
static volatile bool g_stream_active;
static volatile int32_t g_fade_q15;
static bool g_radio_initialized;
static bool g_timer_running;
static portMUX_TYPE g_audio_mux = portMUX_INITIALIZER_UNLOCKED;
static esp_timer_handle_t g_fm_timer;

static fm_apll_cfg_t fm_calc_apll(uint32_t fout_hz, uint32_t dev_hz);
static inline void fm_fifo_push(int16_t sample);
static inline int16_t fm_process_sample(int32_t mono);
static inline int16_t fm_apply_dynamics(int16_t sample);
static inline int16_t fm_apply_preemphasis(int16_t sample);
static inline int16_t fm_condition_output(int16_t sample);
static void fm_update_input_filter(uint32_t sample_rate_hz);
static inline int16_t fm_apply_fade(int16_t sample);
static bool fm_fifo_pop(int16_t *sample);

static inline uint32_t get_xtal_hz(void)
{
    return rtc_clk_xtal_freq_get() * 1000000UL;
}

void fm_apll_init(void)
{
    g_apll = fm_calc_apll(FM_CARRIER_HZ, MAX_DEV_HZ);

    uint8_t sdm0 = g_apll.base_frac16 & 0xFF;
    uint8_t sdm1 = g_apll.base_frac16 >> 8;
    rtc_clk_apll_enable(true);
    rtc_clk_apll_coeff_set(g_apll.o_div, sdm0, sdm1, g_apll.sdm2);

    ESP_LOGI("FM", "o_div=%u sdm2=%u frac=0x%04X dev=%u LSB",
             g_apll.o_div, g_apll.sdm2, g_apll.base_frac16, g_apll.dev_frac16);
}

static fm_apll_cfg_t fm_calc_apll(uint32_t fout_hz, uint32_t dev_hz)
{
    uint32_t xtal_hz = get_xtal_hz();
    fm_apll_cfg_t cfg = {0};

    while (cfg.o_div < 31) {
        if (fout_hz * 2 * (cfg.o_div + 2) >= 350000000UL) {
            break;
        }
        ++cfg.o_div;
    }

    double mul = (double)fout_hz * 2 * (cfg.o_div + 2) / xtal_hz;
    cfg.sdm2 = (uint8_t)mul - 4;
    double frac = mul - (cfg.sdm2 + 4);
    uint32_t f16 = lround(frac * 65536.0);
    if (f16 == 65536) {
        f16 = 0;
        ++cfg.sdm2;
    }
    cfg.base_frac16 = (uint16_t)f16;

    double lsb_hz = xtal_hz / (2.0 * (cfg.o_div + 2) * 65536.0);
    cfg.dev_frac16 = (uint16_t)lround(dev_hz / lsb_hz);

    cfg.is_rev0 = (efuse_ll_get_chip_ver_rev1() == 0);
    return cfg;
}

static inline void fm_set_deviation(int16_t delta_frac16)
{
    int32_t frac32 = (int32_t)g_apll.base_frac16 + delta_frac16;
    int32_t sdm2 = g_apll.sdm2;

    if (frac32 < 0) {
        int32_t borrow = (-frac32 + 65535) >> 16;
        frac32 += borrow * 65536;
        sdm2 -= borrow;
    } else if (frac32 > 65535) {
        int32_t carry = frac32 >> 16;
        frac32 -= carry * 65536;
        sdm2 += carry;
    }

    if (sdm2 < 0) {
        sdm2 = 0;
        frac32 = 0;
    }
    if (sdm2 > 63) {
        sdm2 = 63;
        frac32 = 65535;
    }


    if (!g_apll.is_rev0 &&
        g_apll.base_frac16 >= g_apll.dev_frac16 &&
        (uint32_t)g_apll.base_frac16 +
            g_apll.dev_frac16 <= 65535U) {

        // Experimental fractional-only update
        REGI2C_WRITE_MASK(I2C_APLL, I2C_APLL_DSDM0,
                        frac32 & 0xFF);

        REGI2C_WRITE_MASK(I2C_APLL, I2C_APLL_DSDM1,
                        (frac32 >> 8) & 0xFF);

    } else {

        // Fallback to the original configuration
        clk_ll_apll_set_config(g_apll.is_rev0,
                            g_apll.o_div,
                            frac32 & 0xFF,
                            frac32 >> 8,
                            (uint8_t)sdm2);
    }

}


void fm_route_to_pin(void)
{
    gpio_set_direction(FM_OUTPUT_GPIO, GPIO_MODE_OUTPUT);

    gpio_set_drive_capability(FM_OUTPUT_GPIO, GPIO_DRIVE_CAP_3);

    REG_SET_FIELD(PIN_CTRL, CLK_OUT1, 6);
    FM_OUTPUT_APPLY_CLK_ROUTE();

    PIN_FUNC_SELECT(FM_OUTPUT_ROUTE_MUX, FM_OUTPUT_ROUTE_FUNC);
}



void fm_unroute_from_pin(void)
{
    PIN_FUNC_SELECT(FM_OUTPUT_ROUTE_MUX, FM_OUTPUT_UNROUTE_FUNC);
    gpio_set_direction(FM_OUTPUT_GPIO, GPIO_MODE_INPUT);
}

void fm_set_output_enabled(bool enabled)
{
    if (g_output_enabled == enabled) {
        return;
    }

    g_output_enabled = enabled;
    if (enabled) {
        fm_route_to_pin();
        ESP_LOGI("FM", "FM output enabled on %s", FM_OUTPUT_GPIO_NAME);
    } else {
        fm_set_deviation(0);
        fm_unroute_from_pin();
        ESP_LOGI("FM", "FM modulation muted");
    }
}


void fm_audio_stream_set_active(bool active)
{
    if (g_stream_active == active) {
        return;
    }

    g_stream_active = active;

    if (g_fm_timer == NULL) {
        return;
    }

    if (active && !g_timer_running) {
        ESP_ERROR_CHECK(
            esp_timer_start_periodic(
                g_fm_timer,
                1000000ULL / FM_OUTPUT_SR_HZ
            )
        );

        g_timer_running = true;
        ESP_LOGI("FM", "FM audio timer started");

    } else if (!active && g_timer_running) {

        ESP_ERROR_CHECK(esp_timer_stop(g_fm_timer));
        g_timer_running = false;

        fm_set_deviation(0);

        ESP_LOGI("FM", "FM audio timer stopped");
    }
}


void fm_radio_init(void)
{
    if (g_radio_initialized) {
        fm_apll_init();
        fm_route_to_pin();
        g_output_enabled = true;
        return;
    }

    // fm_i2s_init();
    fm_apll_init();
    fm_audio_stream_start();
    fm_route_to_pin();
    g_output_enabled = true;
    g_radio_initialized = true;
    ESP_LOGI("FM", "FM radio core initialized");
}

void fm_radio_standby(void)
{
    fm_audio_stream_set_active(false);
    fm_audio_stream_clear();
    fm_set_deviation(0);

    if (g_fm_timer != NULL && g_timer_running) {
        ESP_ERROR_CHECK(esp_timer_stop(g_fm_timer));
        g_timer_running = false;
    }

    fm_unroute_from_pin();
    rtc_clk_apll_enable(false);
    g_output_enabled = false;
    g_stream_active = false;
    ESP_LOGI("FM", "FM radio standby; %s released", FM_OUTPUT_GPIO_NAME);
}

void fm_i2s_init(void)
{
    const i2s_config_t cfg = {
        .mode = I2S_MODE_MASTER | I2S_MODE_TX,
        .sample_rate = FM_OUTPUT_SR_HZ,
        .bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT,
        .channel_format = I2S_CHANNEL_FMT_ONLY_RIGHT,
        .communication_format = I2S_COMM_FORMAT_STAND_PCM_SHORT,
        .use_apll = true,
        .fixed_mclk = FM_CARRIER_HZ,
        .dma_buf_count = 8,
        .dma_buf_len = 128,
        .intr_alloc_flags = ESP_INTR_FLAG_LEVEL2,
    };

    ESP_ERROR_CHECK(i2s_driver_install(I2S_NUM_0, &cfg, 0, NULL));
    ESP_ERROR_CHECK(i2s_start(I2S_NUM_0));
}

static inline void fm_fifo_push(int16_t sample)
{
    portENTER_CRITICAL(&g_audio_mux);

    if (g_fifo_count == FM_AUDIO_FIFO_SAMPLES) {
        g_fifo_read_idx = (g_fifo_read_idx + 1U) % FM_AUDIO_FIFO_SAMPLES;
        --g_fifo_count;
    }

    g_audio_fifo[g_fifo_write_idx] = sample;
    g_fifo_write_idx = (g_fifo_write_idx + 1U) % FM_AUDIO_FIFO_SAMPLES;
    ++g_fifo_count;

    portEXIT_CRITICAL(&g_audio_mux);
}

static inline int16_t fm_soft_limit(int32_t v)
{
    if (v > FM_AUDIO_LIMIT) {
        v = FM_AUDIO_LIMIT + ((v - FM_AUDIO_LIMIT) >> 3);
    } else if (v < -FM_AUDIO_LIMIT) {
        v = -FM_AUDIO_LIMIT + ((v + FM_AUDIO_LIMIT) >> 3);
    }

    if (v > 32767) {
        return 32767;
    }
    if (v < -32768) {
        return -32768;
    }
    return (int16_t)v;
}

static void fm_update_input_filter(uint32_t sample_rate_hz)
{
    double cutoff_hz = FM_LPF_CUTOFF_HZ;
    if (sample_rate_hz > 0 && cutoff_hz > ((double)sample_rate_hz * 0.35)) {
        cutoff_hz = (double)sample_rate_hz * 0.35;
    }

    double alpha = 1.0 - exp((-2.0 * M_PI * cutoff_hz) / (double)sample_rate_hz);
    if (alpha < (1.0 / 32768.0)) {
        alpha = 1.0 / 32768.0;
    } else if (alpha > 1.0) {
        alpha = 1.0;
    }

    g_input.lpf_alpha_q15 = (uint16_t)lround(alpha * 32768.0);
    if (g_input.lpf_alpha_q15 == 0) {
        g_input.lpf_alpha_q15 = 1;
    }
}

static inline int16_t fm_process_sample(int32_t mono)
{
    int32_t dc_filtered = mono - g_input.dc_prev_x + ((g_input.dc_prev_y * 32604) >> 15);
    g_input.dc_prev_x = mono;
    g_input.dc_prev_y = dc_filtered;

    int32_t driven = (dc_filtered * FM_AUDIO_GAIN_Q8) >> 8;
    int16_t limited = fm_soft_limit(driven);
    int32_t alpha_q15 = g_input.lpf_alpha_q15;

    g_input.lpf1_y += (((int32_t)limited - g_input.lpf1_y) * alpha_q15) >> 15;
    g_input.lpf2_y += ((g_input.lpf1_y - g_input.lpf2_y) * alpha_q15) >> 15;
    g_input.lpf3_y += ((g_input.lpf2_y - g_input.lpf3_y) * alpha_q15) >> 15;

    return fm_soft_limit(g_input.lpf3_y);
}

static inline int16_t fm_apply_dynamics(int16_t sample)
{
    int32_t abs_sample = (sample >= 0) ? sample : -sample;
    int32_t env = g_input.comp_env;

    if (abs_sample > env) {
        env += (abs_sample - env) >> FM_COMP_ATTACK_SHIFT;
    } else {
        env += (abs_sample - env) >> FM_COMP_RELEASE_SHIFT;
    }

    g_input.comp_env = env;

    if (env < FM_NOISE_GATE_LEVEL && abs_sample < FM_NOISE_GATE_LEVEL) {
        g_input.comp_gain_q12 += ((4096 - g_input.comp_gain_q12) >> FM_COMP_GAIN_SMOOTH);
        return 0;
    }

    int32_t ref_level = env;
    if (ref_level < FM_COMP_FLOOR_LEVEL) {
        ref_level = FM_COMP_FLOOR_LEVEL;
    }

    int32_t desired_gain_q12 = (FM_COMP_TARGET_LEVEL << 12) / ref_level;
    if (desired_gain_q12 > FM_COMP_MAX_GAIN_Q12) {
        desired_gain_q12 = FM_COMP_MAX_GAIN_Q12;
    } else if (desired_gain_q12 < FM_COMP_MIN_GAIN_Q12) {
        desired_gain_q12 = FM_COMP_MIN_GAIN_Q12;
    }

    g_input.comp_gain_q12 +=
        ((desired_gain_q12 - g_input.comp_gain_q12) >> FM_COMP_GAIN_SMOOTH);

    return fm_soft_limit(((int32_t)sample * g_input.comp_gain_q12) >> 12);
}

static inline int16_t fm_apply_preemphasis(int16_t sample)
{
    int32_t shaped = sample +
                     ((((int32_t)sample - (int32_t)g_input.preemph_prev) * FM_PREEMPHASIS_Q15) >>
                      15);
    g_input.preemph_prev = sample;
    shaped = (shaped * FM_OUTPUT_MAKEUP_Q8) >> 8;
    return fm_soft_limit(shaped);
}

static inline int16_t fm_condition_output(int16_t sample)
{
    int32_t delta = (int32_t)sample - (int32_t)g_input.output_prev;
    if (delta > FM_OUTPUT_SLEW_LIMIT) {
        sample = g_input.output_prev + FM_OUTPUT_SLEW_LIMIT;
    } else if (delta < -FM_OUTPUT_SLEW_LIMIT) {
        sample = g_input.output_prev - FM_OUTPUT_SLEW_LIMIT;
    }

    g_input.output_prev = sample;
    return sample;
}

static inline int16_t fm_apply_fade(int16_t sample)
{
    int32_t fade = g_fade_q15;

    if (g_stream_active) {
        fade += FM_AUDIO_FADE_STEP;
        if (fade > 32768) {
            fade = 32768;
        }
    } else {
        fade -= FM_AUDIO_FADE_STEP;
        if (fade < 0) {
            fade = 0;
        }
    }

    g_fade_q15 = fade;
    return (int16_t)(((int32_t)sample * fade) >> 15);
}

static bool IRAM_ATTR fm_fifo_pop(int16_t *sample)
{
    bool has_sample = false;

    portENTER_CRITICAL_ISR(&g_audio_mux);
    if (g_fifo_count > 0) {
        *sample = g_audio_fifo[g_fifo_read_idx];
        g_fifo_read_idx = (g_fifo_read_idx + 1U) % FM_AUDIO_FIFO_SAMPLES;
        --g_fifo_count;
        has_sample = true;
    }
    portEXIT_CRITICAL_ISR(&g_audio_mux);

    return has_sample;
}

void fm_audio_stream_clear(void)
{
    portENTER_CRITICAL(&g_audio_mux);
    g_fifo_read_idx = 0;
    g_fifo_write_idx = 0;
    g_fifo_count = 0;
    g_input.emit_accum = 0;
    g_input.dc_prev_x = 0;
    g_input.dc_prev_y = 0;
    g_input.lpf1_y = 0;
    g_input.lpf2_y = 0;
    g_input.lpf3_y = 0;
    g_input.interp_prev = 0;
    g_input.preemph_prev = 0;
    g_input.output_prev = 0;
    g_input.comp_env = 0;
    g_input.comp_gain_q12 = 4096;
    g_input.interp_ready = false;
    g_fade_q15 = 0;
    portEXIT_CRITICAL(&g_audio_mux);
}

void fm_audio_stream_set_format(uint32_t sample_rate_hz, uint8_t channels)
{
    if (sample_rate_hz == 0) {
        sample_rate_hz = 44100;
    }
    if (channels == 0) {
        channels = 2;
    }

    portENTER_CRITICAL(&g_audio_mux);
    g_input.sample_rate_hz = sample_rate_hz;
    g_input.channels = channels;
    g_input.emit_accum = 0;
    g_input.dc_prev_x = 0;
    g_input.dc_prev_y = 0;
    g_input.lpf1_y = 0;
    g_input.lpf2_y = 0;
    g_input.lpf3_y = 0;
    g_input.interp_prev = 0;
    g_input.preemph_prev = 0;
    g_input.output_prev = 0;
    g_input.comp_env = 0;
    g_input.comp_gain_q12 = 4096;
    g_input.interp_ready = false;
    portEXIT_CRITICAL(&g_audio_mux);

    fm_update_input_filter(sample_rate_hz);

    ESP_LOGI("FM", "Audio input format: %lu Hz, %u channel(s), LPF alpha=%u",
             (unsigned long)sample_rate_hz, channels, (unsigned)g_input.lpf_alpha_q15);
}

size_t fm_audio_stream_push_pcm(const uint8_t *data, size_t len)
{
    if (data == NULL || len < sizeof(int16_t)) {
        return 0;
    }

    uint32_t sample_rate_hz = g_input.sample_rate_hz;
    uint8_t channels = g_input.channels;
    size_t frame_bytes = (size_t)channels * sizeof(int16_t);
    if (frame_bytes == 0 || len < frame_bytes) {
        return 0;
    }

    const int16_t *pcm = (const int16_t *)data;
    size_t frames = len / frame_bytes;
    size_t emitted = 0;

    for (size_t i = 0; i < frames; ++i) {
        int32_t mono = pcm[i * channels];
        if (channels >= 2) {
            mono += pcm[i * channels + 1];
            mono /= 2;
        }

        int16_t filtered = fm_process_sample(mono);

        if (!g_input.interp_ready) {
            g_input.interp_prev = filtered;
            g_input.interp_ready = true;
        } else {
            uint32_t phase_before = g_input.emit_accum;
            g_input.emit_accum += FM_OUTPUT_SR_HZ;

            if (g_input.emit_accum >= sample_rate_hz) {
                uint32_t numer = sample_rate_hz - phase_before;
                uint32_t alpha_q15 = (uint32_t)(((uint64_t)numer << 15) / FM_OUTPUT_SR_HZ);
                if (alpha_q15 > 32768U) {
                    alpha_q15 = 32768U;
                }

                int32_t interp = ((int32_t)g_input.interp_prev * (int32_t)(32768U - alpha_q15)) +
                                 ((int32_t)filtered * (int32_t)alpha_q15);
                int16_t out = fm_apply_dynamics((int16_t)(interp >> 15));
                out = fm_apply_preemphasis(out);
                out = fm_condition_output(out);
                fm_fifo_push(out);

                do {
                    g_input.emit_accum -= sample_rate_hz;
                } while (g_input.emit_accum >= sample_rate_hz);

                ++emitted;
            }

            g_input.interp_prev = filtered;
        }
    }

    return emitted;
}

bool fm_audio_stream_has_prefill(void)
{
    return g_timer_running || g_fifo_count >= FM_PREFILL_SAMPLES;
}

static void IRAM_ATTR fm_timer_cb(void *arg)
{
    int16_t audio = 0;
    (void)arg;

    if (g_stream_active && !fm_fifo_pop(&audio)) {
        audio = 0;
    }
    audio = fm_apply_fade(audio);

    if (!g_output_enabled) {
        fm_set_deviation(0);
        return;
    }

    int16_t delta = (int32_t)audio * g_apll.dev_frac16 / 32768;
    fm_set_deviation(delta);
}

void fm_audio_stream_start(void)
{
    if (g_fm_timer != NULL) {
        return;
    }

    const esp_timer_create_args_t timer_cfg = {
        .callback = fm_timer_cb,
        .name = "fm_audio",
    };

    ESP_ERROR_CHECK(esp_timer_create(&timer_cfg, &g_fm_timer));
}

void fm_cancel_boot_audio(void)
{
    // Kept for the A2DP callback path; standalone build has no boot audio.
}
