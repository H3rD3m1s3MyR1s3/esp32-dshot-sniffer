// DShot600 sniffer/decoder for ESP32-C3 — bench tool to validate the
// AP_HAL_ESP32 DShot RCOutput backend without a real ESC/motor.
//
// Wiring:  S3 DShot pad (e.g. ch3 -> GPIO8) --> C3 DSHOT_GPIO,  COMMON GND.
// Signal:  DShot600, line idle LOW, each bit = rising edge then fall.
//          bit period 1.667 us; t1h(=1) 1.25 us; t0h(=0) 0.625 us.
//
// Prints a decoded frame (throttle/command value, telemetry bit, CRC OK/BAD)
// whenever the commanded value changes, plus a once-per-second heartbeat with
// frame count and CRC-good ratio (the backend streams ~1 kHz, too fast to log
// every frame).

#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/rmt_rx.h"
#include "esp_log.h"
#include "esp_timer.h"

#define DSHOT_GPIO          4          // C3 input pin the S3 DShot pad feeds
#define RMT_RESOLUTION_HZ   40000000   // 25 ns / tick

// High-time threshold (ticks @25 ns): t0h=25, t1h=50 -> split at ~37.
#define HIGH_TICKS_THRESHOLD 37

static const char *TAG = "dshot";
static QueueHandle_t s_rx_queue;

static bool IRAM_ATTR on_recv_done(rmt_channel_handle_t chan,
                                   const rmt_rx_done_event_data_t *edata,
                                   void *ctx)
{
    BaseType_t hp = pdFALSE;
    xQueueSendFromISR(s_rx_queue, edata, &hp);
    return hp == pdTRUE;
}

void app_main(void)
{
    // Give the native USB-JTAG CDC time to enumerate + the host to attach
    // before we print, and print the banner a few times so a late reader
    // still catches it.
    for (int i = 0; i < 5; i++) {
        ESP_LOGI(TAG, "=== DShot C3 sniffer boot (%d) ===", i);
        vTaskDelay(pdMS_TO_TICKS(400));
    }

    s_rx_queue = xQueueCreate(4, sizeof(rmt_rx_done_event_data_t));

    rmt_rx_channel_config_t rx_cfg = {
        .clk_src        = RMT_CLK_SRC_DEFAULT,
        .resolution_hz  = RMT_RESOLUTION_HZ,
        .mem_block_symbols = 48,   // C3: max 48 words per RMT channel
        .gpio_num       = DSHOT_GPIO,
    };
    rmt_channel_handle_t rx_chan = NULL;
    esp_err_t err;
    // Don't ESP_ERROR_CHECK (panic wipes the USB-JTAG buffer on reset) —
    // log and idle so the failure is visible.
    if ((err = rmt_new_rx_channel(&rx_cfg, &rx_chan)) != ESP_OK) {
        while (1) { ESP_LOGE(TAG, "rmt_new_rx_channel failed: %s", esp_err_to_name(err)); vTaskDelay(pdMS_TO_TICKS(1000)); }
    }
    rmt_rx_event_callbacks_t cbs = { .on_recv_done = on_recv_done };
    if ((err = rmt_rx_register_event_callbacks(rx_chan, &cbs, NULL)) != ESP_OK) {
        while (1) { ESP_LOGE(TAG, "register_cbs failed: %s", esp_err_to_name(err)); vTaskDelay(pdMS_TO_TICKS(1000)); }
    }
    if ((err = rmt_enable(rx_chan)) != ESP_OK) {
        while (1) { ESP_LOGE(TAG, "rmt_enable failed: %s", esp_err_to_name(err)); vTaskDelay(pdMS_TO_TICKS(1000)); }
    }

    // Terminate a reception when the line stays put longer than any in-frame
    // low (worst case a '0' bit low ~= 1.04 us); 5 us cleanly ends the frame.
    // min filters sub-200 ns glitches (< t0h).
    rmt_receive_config_t recv_cfg = {
        .signal_range_min_ns = 200,
        .signal_range_max_ns = 5000,
    };

    static rmt_symbol_word_t raw[64];
    rmt_rx_done_event_data_t rx;

    ESP_LOGI(TAG, "listening for DShot600 on GPIO%d ...", DSHOT_GPIO);
    ESP_ERROR_CHECK(rmt_receive(rx_chan, raw, sizeof(raw), &recv_cfg));

    int      last_value = -1;
    uint32_t frames = 0, crc_ok = 0;
    int64_t  next_hb_us = esp_timer_get_time() + 1000000;

    while (1) {
        if (xQueueReceive(s_rx_queue, &rx, pdMS_TO_TICKS(1000)) == pdTRUE) {
            if (rx.num_symbols >= 16) {
                uint16_t frame = 0;
                for (int i = 0; i < 16; i++) {
                    // duration0 is the leading HIGH portion of each bit
                    uint32_t high = rx.received_symbols[i].duration0;
                    int bit = (high > HIGH_TICKS_THRESHOLD) ? 1 : 0;
                    frame = (frame << 1) | bit;
                }
                uint16_t payload  = frame >> 4;        // 11 value + 1 telem
                uint16_t value    = frame >> 5;        // throttle 48..2047 / cmd 0..47
                uint8_t  telem    = (frame >> 4) & 1;
                uint8_t  crc_rx   = frame & 0xF;
                uint8_t  crc_calc = (payload ^ (payload >> 4) ^ (payload >> 8)) & 0xF;
                bool ok = (crc_rx == crc_calc);

                frames++;
                if (ok) crc_ok++;

                if ((int)value != last_value) {
                    ESP_LOGI(TAG, "frame=0x%04X value=%4u telem=%u crc=%s",
                             frame, value, telem, ok ? "OK" : "BAD");
                    last_value = value;
                }
            }
            // A reception completed → safe to re-arm for the next frame.
            ESP_ERROR_CHECK(rmt_receive(rx_chan, raw, sizeof(raw), &recv_cfg));
        } else {
            // Timeout: the initial rmt_receive is STILL pending (no signal
            // completed it), so do NOT re-arm here — that returns
            // ESP_ERR_INVALID_STATE. Just report and keep waiting.
            ESP_LOGW(TAG, "SILENT — no frames in 1 s (check wiring / MOT_PWM_TYPE=6)");
        }

        int64_t now = esp_timer_get_time();
        if (now >= next_hb_us) {
            if (frames)
                ESP_LOGI(TAG, "[hb] %lu frames/s, CRC ok %lu/%lu",
                         (unsigned long)frames, (unsigned long)crc_ok,
                         (unsigned long)frames);
            frames = crc_ok = 0;
            next_hb_us = now + 1000000;
        }
    }
}
