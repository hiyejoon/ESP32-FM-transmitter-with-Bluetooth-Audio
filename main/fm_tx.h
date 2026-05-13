#ifndef FM_TX_H
#define FM_TX_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    uint8_t  o_div, sdm2;      // integer part
    uint16_t base_frac16;      // 16-bit fractional (sdm1:sdm0)
    uint16_t dev_frac16;       // ±deviation in the same units
    bool     is_rev0;
} fm_apll_cfg_t;

void fm_i2s_init(void);
void fm_apll_init(void);
void fm_route_to_pin(void);
void fm_unroute_from_pin(void);
void fm_set_output_enabled(bool enabled);
void fm_radio_init(void);
void fm_radio_standby(void);
void fm_audio_stream_start(void);
void fm_audio_stream_set_active(bool active);
void fm_audio_stream_clear(void);
void fm_audio_stream_set_format(uint32_t sample_rate_hz, uint8_t channels);
size_t fm_audio_stream_push_pcm(const uint8_t *data, size_t len);
bool fm_audio_stream_has_prefill(void);
void fm_cancel_boot_audio(void);

#endif // FM_TX_H
