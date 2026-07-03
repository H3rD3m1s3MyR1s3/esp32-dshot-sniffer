// C3 ESC-telemetry EMULATOR for the bidir-DShot full-chain test.
//
// Continuously replays the GCR-encoded bidir-DShot telemetry reply for a KNOWN
// eRPM (word 100 -> the S3 backend should decode get_erpm == 6000), with an
// inter-frame gap so the S3's RX window can align to a full frame. Open-drain on
// GPIO4 (active-low pulses, released high between) — matches the shared inverted
// line. Waveform generated + validated by scratchpad/bdshot_decode_test.cpp.
//
// Bench: C3 GPIO4 <--shared wire--> S3 GPIO8, common GND, pull-up.
// PASS = the S3 (bidir DShot backend) console reports get_erpm == 6000.

#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/rmt_tx.h"
#include "driver/rmt_encoder.h"
#include "driver/gpio.h"
#include "esp_log.h"

#define DRIVE_GPIO   4
#define RMT_RES_HZ   80000000     // 12.5 ns/tick (matches the S3; bit_ticks=107)

static const char *TAG = "c3esc";

// GCR reply for eRPM word 100 (-> get_erpm 6000), from the validated host encoder.
static const rmt_symbol_word_t GCR_REPLY[] = {
    {.duration0=107,.level0=0,.duration1=107,.level1=1},
    {.duration0=321,.level0=0,.duration1=107,.level1=1},
    {.duration0=214,.level0=0,.duration1=107,.level1=1},
    {.duration0=214,.level0=0,.duration1=107,.level1=1},
    {.duration0=107,.level0=0,.duration1=214,.level1=1},
    {.duration0=214,.level0=0,.duration1=107,.level1=1},
    {.duration0=214,.level0=0,.duration1=107,.level1=1},
};

void app_main(void)
{
    ESP_LOGI(TAG, "ESC emulator on GPIO%d: replaying GCR reply for eRPM word 100 (get_erpm=6000)", DRIVE_GPIO);

    rmt_tx_channel_config_t txc = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = RMT_RES_HZ,
        .mem_block_symbols = 48,
        .trans_queue_depth = 4,
        .gpio_num = DRIVE_GPIO,
        .flags = {},   // TEST: push-pull for sharp edges (weak OD pull-up distorted the run lengths)
    };
    rmt_channel_handle_t tx = NULL;
    ESP_ERROR_CHECK(rmt_new_tx_channel(&txc, &tx));

    rmt_copy_encoder_config_t cc = {};
    rmt_encoder_handle_t enc = NULL;
    ESP_ERROR_CHECK(rmt_new_copy_encoder(&cc, &enc));
    ESP_ERROR_CHECK(rmt_enable(tx));

    // gap must idle HIGH (like a real bidir line) so it delimits the frame — else the
    // low inter-frame gap merges with the frame's first low run and misaligns the S3.
    rmt_transmit_config_t txcfg = { .loop_count = 0, .flags = { .eot_level = 1 } };
    while (1) {
        // emit one GCR reply frame, then leave a gap (line released high) so the
        // S3's RX can see a frame boundary and align. ~1 kHz repeat (matches DShot).
        rmt_transmit(tx, enc, GCR_REPLY, sizeof(GCR_REPLY), &txcfg);
        rmt_tx_wait_all_done(tx, 10);
        esp_rom_delay_us(60);   // inter-frame gap > the S3's 30us idle threshold
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}
