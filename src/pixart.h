#pragma once

/**
 * @file pixart.h
 *
 * @brief Common header file for all optical motion sensor by PIXART
 */

#include <zephyr/device.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/sensor.h>

#ifdef __cplusplus
extern "C" {
#endif

enum pixart_input_mode { MOVE = 0, SCROLL, SNIPE, BALL_ACTION };

/* device data structure */
struct pixart_data {
    const struct device *dev;

    enum pixart_input_mode curr_mode;
    uint32_t curr_cpi;
    int32_t scroll_delta_x;
    int32_t scroll_delta_y;
    int32_t ball_action_delta_x;
    int32_t ball_action_delta_y;

#ifdef CONFIG_PMW3610_POLLING_RATE_125_SW
    int64_t last_poll_time;
    int16_t last_x;
    int16_t last_y;
#endif

    // motion interrupt isr
    struct gpio_callback irq_gpio_cb;
    // the work structure holding the trigger job
    struct k_work trigger_work;

    // the work structure for delayable init steps
    struct k_work_delayable init_work;
    int async_init_step;

    //
    bool ready;           // whether init is finished successfully
    bool last_read_burst; // todo: needed?
    int err;              // error code during async init

    // for pmw3610 smart algorithm
    // データシートの疑似コードの flag と同じ意味：true = 0x32 に 0x80（補正を無効）を書いた状態
    bool sw_smart_flag;
    // 0x32 に最後に書いた状態（0 = まだ書いていない、1 = 0x00 有効、2 = 0x80 無効）。再起動で 0
    uint8_t smart_state;

    // 診断用（pmw3610_diag.h）
    uint8_t product_id;
    uint32_t irq_count;
    uint32_t report_count;
    int last_report_err;
    bool edge_irq; // true: 動きの割り込みをエッジ（変化の瞬間）で受ける / false: レベル（低い間ずっと）

    // センサーの見え方（pmw3610_diag_take_quality で読み出す）
    uint8_t q_squal;      // 最後に読んだ SQUAL
    uint16_t q_shutter;   // 最後に読んだシャッター値
    uint8_t q_squal_min;  // 前回の読み出し以降の SQUAL の最小・最大
    uint8_t q_squal_max;
    uint16_t q_shutter_max;
    uint32_t q_reads;     // 前回の読み出し以降に動きを読んだ回数
    uint32_t q_dropped;   // 前回の読み出し以降に「見え方が悪い」として捨てた回数

    // 小さな動きのフィルター
    int64_t jit_start_ms;
    int32_t jit_acc_x;
    int32_t jit_acc_y;
    int64_t jit_last_pass_ms;
};

// ball action config data structure
struct ball_action_cfg {
    size_t bindings_len;
    struct zmk_behavior_binding *bindings;
    uint8_t layers[ZMK_KEYMAP_LAYERS_LEN];
    size_t layers_len;
    uint32_t tick;
    uint32_t wait_ms;
    uint32_t tap_ms;
};

// device config data structure
struct pixart_config {
    struct gpio_dt_spec irq_gpio;
    struct spi_dt_spec bus;
    struct gpio_dt_spec cs_gpio;
    size_t scroll_layers_len;
    int32_t *scroll_layers;
    size_t snipe_layers_len;
    int32_t *snipe_layers;
    struct ball_action_cfg **ball_actions;
    size_t ball_actions_len;
};

#ifdef __cplusplus
}
#endif

/**
 * @}
 */
