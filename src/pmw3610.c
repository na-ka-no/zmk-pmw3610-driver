/*
 * Copyright (c) 2022 The ZMK Contributors
 *
 * SPDX-License-Identifier: MIT
 */

#define DT_DRV_COMPAT nakano_pmw3610

// 12-bit two's complement value to int16_t
// adapted from https://stackoverflow.com/questions/70802306/convert-a-12-bit-signed-number-in-c
#define TOINT16(val, bits) (((struct { int16_t value : bits; }){val}).value)

#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/input/input.h>
#include <zephyr/device.h>
#include <zephyr/sys/dlist.h>
#include <drivers/behavior.h>
#include <zmk/keymap.h>
#include <zmk/behavior.h>
#include <zmk/keys.h>
#include <zmk/behavior_queue.h>
#include <zmk/event_manager.h>
#include <zmk/events/position_state_changed.h>
#include <zmk/events/layer_state_changed.h>
#include <pmw3610_runtime.h>
#include "pmw3610.h"

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(pmw3610, CONFIG_INPUT_LOG_LEVEL);


//////// Sensor initialization steps definition //////////
// init is done in non-blocking manner (i.e., async), a //
// delayable work is defined for this purpose           //
enum pmw3610_init_step {
    ASYNC_INIT_STEP_POWER_UP,  // reset cs line and assert power-up reset
    ASYNC_INIT_STEP_CLEAR_OB1, // clear observation1 register for self-test check
    ASYNC_INIT_STEP_CHECK_OB1, // check the value of observation1 register after self-test check
    ASYNC_INIT_STEP_CONFIGURE, // set other registes like cpi and donwshift time (run, rest1, rest2)
                               // and clear motion registers

    ASYNC_INIT_STEP_COUNT // end flag
};

/* Timings (in ms) needed in between steps to allow each step finishes succussfully. */
// - Since MCU is not involved in the sensor init process, i is allowed to do other tasks.
//   Thus, k_sleep or delayed schedule can be used.
static const int32_t async_init_delay[ASYNC_INIT_STEP_COUNT] = {
    [ASYNC_INIT_STEP_POWER_UP] = 10, // test shows > 5ms needed
    [ASYNC_INIT_STEP_CLEAR_OB1] =
        200,                          // 150 us required, test shows too short,
                                      // also power-up reset is added in this step, thus using 50 ms
    [ASYNC_INIT_STEP_CHECK_OB1] = 50, // 10 ms required in spec,
                                      // test shows too short,
                                      // especially when integrated with display,
                                      // > 50ms is needed
    [ASYNC_INIT_STEP_CONFIGURE] = 0,
};

static int pmw3610_async_init_power_up(const struct device *dev);
static int pmw3610_async_init_clear_ob1(const struct device *dev);
static int pmw3610_async_init_check_ob1(const struct device *dev);
static int pmw3610_async_init_configure(const struct device *dev);

static int (*const async_init_fn[ASYNC_INIT_STEP_COUNT])(const struct device *dev) = {
    [ASYNC_INIT_STEP_POWER_UP] = pmw3610_async_init_power_up,
    [ASYNC_INIT_STEP_CLEAR_OB1] = pmw3610_async_init_clear_ob1,
    [ASYNC_INIT_STEP_CHECK_OB1] = pmw3610_async_init_check_ob1,
    [ASYNC_INIT_STEP_CONFIGURE] = pmw3610_async_init_configure,
};

//////// Runtime settings (pmw3610_runtime.h) //////////
// ビルド時の設定（Kconfig）を初期値として、実行中に変更できる値
static uint32_t rt_cpi = CONFIG_PMW3610_CPI;
static uint32_t rt_scroll_tick = CONFIG_PMW3610_SCROLL_TICK;
static bool rt_automouse_on = true;
static uint32_t rt_automouse_ms = CONFIG_PMW3610_AUTOMOUSE_TIMEOUT_MS;
/* 賢い補正（データシートの「表面の対応範囲を広げるアルゴリズム」）
 * 0 = 何もしない、1 = 自動（データシートどおり）、2 = 常に有効（0x00）、3 = 常に無効（0x80） */
static uint8_t rt_smart_mode = IS_ENABLED(CONFIG_PMW3610_SMART_ALGORITHM) ? 1 : 0;
static bool rt_force_awake = IS_ENABLED(CONFIG_PMW3610_FORCE_AWAKE);
static const struct device *rt_dev; /* 実行中の変更をすぐ反映するため */

/* PERFORMANCE レジスタの値：休止させないなら Force awake（0xF?）、あとは Kconfig の読み取り間隔 */
static uint8_t performance_value(void) {
    return (rt_force_awake ? 0xF0 : 0x00) | PMW3610_POLLING_RATE_VALUE;
}
static uint8_t rt_squal_min = 0;  /* 0 = 捨てない */

/* センサーの取り付けの向き（時計回りに 90° 単位、0〜3）。初期値は CONFIG_PMW3610_ORIENTATION_* */
static uint8_t rt_orientation = IS_ENABLED(CONFIG_PMW3610_ORIENTATION_90)    ? 1
                                : IS_ENABLED(CONFIG_PMW3610_ORIENTATION_180) ? 2
                                : IS_ENABLED(CONFIG_PMW3610_ORIENTATION_270) ? 3
                                                                             : 0;

/* オートマウスレイヤーに入る動きの大きさ（これより大きく動いたら入る）。初期値は CONFIG_PMW3610_MOVEMENT_THRESHOLD */
static uint16_t rt_am_threshold = CONFIG_PMW3610_MOVEMENT_THRESHOLD;

/* PC に送る回数を毎秒 250 回にするか。CONFIG_PMW3610_POLLING_RATE_125_SW のときは、センサーを毎秒 250 回読み、
 * 2 回分をまとめて 125 回送っている。true にすると、まとめずに毎回送る（それ以外の設定では何もしない） */
static bool rt_report_250 = IS_ENABLED(CONFIG_PMW3610_POLLING_RATE_250);

/* オートマウスレイヤー（0 以下 = 使わない）。初期値はデバイスツリーの automouse-layer */
static int rt_automouse_layer = DT_PROP(DT_DRV_INST(0), automouse_layer);

/* スクロールにするレイヤーと向き。レイヤーごとに 2 ビット（レイヤー n は 2n ビット目から）
 *   0 = スクロールにしない、1 = 縦横、2 = 縦だけ、3 = 横だけ
 * 初期値はデバイスツリーの scroll-layers（すべて縦横） */
#define SCROLL_LAYER_BIT(node, prop, idx) | (1u << (2 * DT_PROP_BY_IDX(node, prop, idx)))
static uint32_t rt_scroll_modes =
    0 DT_FOREACH_PROP_ELEM(DT_DRV_INST(0), scroll_layers, SCROLL_LAYER_BIT);
static uint8_t scroll_axis = PMW3610_SCROLL_BOTH; /* いまのスクロールレイヤーの向き */
static uint8_t rt_jitter = 0;     /* 0 = フィルターなし */

/* 小さな動きのフィルター：動き始めは、この時間内の合計が rt_jitter を超えたときだけ通す */
#define JITTER_WINDOW_MS 150
/* いったん通したら、この時間動きが途切れるまでは全部通す */
#define JITTER_HOLD_MS 100

//////// Function definitions //////////

// checked and keep
static int spi_cs_ctrl(const struct device *dev, bool enable) {
    const struct pixart_config *config = dev->config;
    int err;

    if (!enable) {
        k_busy_wait(T_NCS_SCLK);
    }

    err = gpio_pin_set_dt(&config->cs_gpio, (int)enable);
    if (err) {
        LOG_ERR("SPI CS ctrl failed");
    }

    if (enable) {
        k_busy_wait(T_NCS_SCLK);
    }

    return err;
}

// checked and keep
static int reg_read(const struct device *dev, uint8_t reg, uint8_t *buf) {
    int err;
    /* struct pixart_data *data = dev->data; */
    const struct pixart_config *config = dev->config;

    __ASSERT_NO_MSG((reg & SPI_WRITE_BIT) == 0);

    err = spi_cs_ctrl(dev, true);
    if (err) {
        return err;
    }

    /* Write register address. */
    const struct spi_buf tx_buf = {.buf = &reg, .len = 1};
    const struct spi_buf_set tx = {.buffers = &tx_buf, .count = 1};

    err = spi_write_dt(&config->bus, &tx);
    if (err) {
        LOG_ERR("Reg read failed on SPI write");
        return err;
    }

    k_busy_wait(T_SRAD);

    /* Read register value. */
    struct spi_buf rx_buf = {
        .buf = buf,
        .len = 1,
    };
    const struct spi_buf_set rx = {
        .buffers = &rx_buf,
        .count = 1,
    };

    err = spi_read_dt(&config->bus, &rx);
    if (err) {
        LOG_ERR("Reg read failed on SPI read");
        return err;
    }

    err = spi_cs_ctrl(dev, false);
    if (err) {
        return err;
    }

    k_busy_wait(T_SRX);

    return 0;
}

// primitive write without enable/disable spi clock on the sensor
static int _reg_write(const struct device *dev, uint8_t reg, uint8_t val) {
    int err;
    /* struct pixart_data *data = dev->data; */
    const struct pixart_config *config = dev->config;

    __ASSERT_NO_MSG((reg & SPI_WRITE_BIT) == 0);

    err = spi_cs_ctrl(dev, true);
    if (err) {
        return err;
    }

    uint8_t buf[] = {SPI_WRITE_BIT | reg, val};
    const struct spi_buf tx_buf = {.buf = buf, .len = ARRAY_SIZE(buf)};
    const struct spi_buf_set tx = {.buffers = &tx_buf, .count = 1};

    err = spi_write_dt(&config->bus, &tx);
    if (err) {
        LOG_ERR("Reg write failed on SPI write");
        return err;
    }

    k_busy_wait(T_SCLK_NCS_WR);

    err = spi_cs_ctrl(dev, false);
    if (err) {
        return err;
    }

    k_busy_wait(T_SWX);

    return 0;
}

static int reg_write(const struct device *dev, uint8_t reg, uint8_t val) {
    int err;

    // enable spi clock
    err = _reg_write(dev, PMW3610_REG_SPI_CLK_ON_REQ, PMW3610_SPI_CLOCK_CMD_ENABLE);
    if (unlikely(err != 0)) {
        return err;
    }

    // write the target register
    err = _reg_write(dev, reg, val);
    if (unlikely(err != 0)) {
        return err;
    }

    // disable spi clock to save power
    err = _reg_write(dev, PMW3610_REG_SPI_CLK_ON_REQ, PMW3610_SPI_CLOCK_CMD_DISABLE);
    if (unlikely(err != 0)) {
        return err;
    }

    return 0;
}

static int motion_burst_read(const struct device *dev, uint8_t *buf, size_t burst_size) {
    int err;
    /* struct pixart_data *data = dev->data; */
    const struct pixart_config *config = dev->config;

    __ASSERT_NO_MSG(burst_size <= PMW3610_MAX_BURST_SIZE);

    err = spi_cs_ctrl(dev, true);
    if (err) {
        return err;
    }

    /* Send motion burst address */
    uint8_t reg_buf[] = {PMW3610_REG_MOTION_BURST};
    const struct spi_buf tx_buf = {.buf = reg_buf, .len = ARRAY_SIZE(reg_buf)};
    const struct spi_buf_set tx = {.buffers = &tx_buf, .count = 1};

    err = spi_write_dt(&config->bus, &tx);
    if (err) {
        LOG_ERR("Motion burst failed on SPI write");
        return err;
    }

    k_busy_wait(T_SRAD_MOTBR);

    const struct spi_buf rx_buf = {
        .buf = buf,
        .len = burst_size,
    };
    const struct spi_buf_set rx = {.buffers = &rx_buf, .count = 1};

    err = spi_read_dt(&config->bus, &rx);
    if (err) {
        LOG_ERR("Motion burst failed on SPI read");
        return err;
    }

    err = spi_cs_ctrl(dev, false);
    if (err) {
        return err;
    }

    /* Terminate burst */
    k_busy_wait(T_BEXIT);

    return 0;
}

/** Writing an array of registers in sequence, used in power-up register initialization and running
 * mode switching */
static int burst_write(const struct device *dev, const uint8_t *addr, const uint8_t *buf,
                       size_t size) {
    int err;

    // enable spi clock
    err = _reg_write(dev, PMW3610_REG_SPI_CLK_ON_REQ, PMW3610_SPI_CLOCK_CMD_ENABLE);
    if (unlikely(err != 0)) {
        return err;
    }

    /* Write data */
    for (size_t i = 0; i < size; i++) {
        err = _reg_write(dev, addr[i], buf[i]);

        if (err) {
            LOG_ERR("Burst write failed on SPI write (data)");
            return err;
        }
    }

    // disable spi clock to save power
    err = _reg_write(dev, PMW3610_REG_SPI_CLK_ON_REQ, PMW3610_SPI_CLOCK_CMD_DISABLE);
    if (unlikely(err != 0)) {
        return err;
    }

    return 0;
}

static int check_product_id(const struct device *dev) {
    uint8_t product_id = 0x01;
    int err = reg_read(dev, PMW3610_REG_PRODUCT_ID, &product_id);
    if (err) {
        LOG_ERR("Cannot obtain product id");
        return err;
    }
    ((struct pixart_data *)dev->data)->product_id = product_id;

    if (product_id != PMW3610_PRODUCT_ID) {
        LOG_ERR("Incorrect product id 0x%x (expecting 0x%x)!", product_id, PMW3610_PRODUCT_ID);
        return -EIO;
    }

    return 0;
}

static int set_cpi(const struct device *dev, uint32_t cpi) {
    /* Set resolution with CPI step of 200 cpi
     * 0x1: 200 cpi (minimum cpi)
     * 0x2: 400 cpi
     * 0x3: 600 cpi
     * :
     */

    if ((cpi > PMW3610_MAX_CPI) || (cpi < PMW3610_MIN_CPI)) {
        LOG_ERR("CPI value %u out of range", cpi);
        return -EINVAL;
    }

    // Convert CPI to register value
    uint8_t value = (cpi / 200);
    LOG_INF("Setting CPI to %u (reg value 0x%x)", cpi, value);

    /* set the cpi */
    uint8_t addr[] = {0x7F, PMW3610_REG_RES_STEP, 0x7F};
    uint8_t data[] = {0xFF, value, 0x00};
    int err = burst_write(dev, addr, data, 3);
    if (err) {
        LOG_ERR("Failed to set CPI");
        return err;
    }

    struct pixart_data *dev_data = dev->data;
    dev_data->curr_cpi = cpi;

    return 0;
}

static int set_cpi_if_needed(const struct device *dev, uint32_t cpi) {
    struct pixart_data *data = dev->data;
    if (cpi != data->curr_cpi) {
        return set_cpi(dev, cpi);
    }
    return 0;
}

/* Set sampling rate in each mode (in ms) */
static int set_sample_time(const struct device *dev, uint8_t reg_addr, uint32_t sample_time) {
    uint32_t maxtime = 2550;
    uint32_t mintime = 10;
    if ((sample_time > maxtime) || (sample_time < mintime)) {
        LOG_WRN("Sample time %u out of range [%u, %u]", sample_time, mintime, maxtime);
        return -EINVAL;
    }

    uint8_t value = sample_time / mintime;
    LOG_INF("Set sample time to %u ms (reg value: 0x%x)", sample_time, value);

    /* The sample time is (reg_value * mintime ) ms. 0x00 is rounded to 0x1 */
    int err = reg_write(dev, reg_addr, value);
    if (err) {
        LOG_ERR("Failed to change sample time");
    }

    return err;
}

/* Set downshift time in ms. */
// NOTE: The unit of run-mode downshift is related to pos mode rate, which is hard coded to be 4 ms
// The pos-mode rate is configured in pmw3610_async_init_configure
static int set_downshift_time(const struct device *dev, uint8_t reg_addr, uint32_t time) {
    uint32_t maxtime;
    uint32_t mintime;

    switch (reg_addr) {
    case PMW3610_REG_RUN_DOWNSHIFT:
        /*
         * Run downshift time = PMW3610_REG_RUN_DOWNSHIFT
         *                      * 8 * pos-rate (fixed to 4ms)
         */
        maxtime = 32 * 255;
        mintime = 32; // hard-coded in pmw3610_async_init_configure
        break;

    case PMW3610_REG_REST1_DOWNSHIFT:
        /*
         * Rest1 downshift time = PMW3610_REG_RUN_DOWNSHIFT
         *                        * 16 * Rest1_sample_period (default 40 ms)
         */
        maxtime = 255 * 16 * CONFIG_PMW3610_REST1_SAMPLE_TIME_MS;
        mintime = 16 * CONFIG_PMW3610_REST1_SAMPLE_TIME_MS;
        break;

    case PMW3610_REG_REST2_DOWNSHIFT:
        /*
         * Rest2 downshift time = PMW3610_REG_REST2_DOWNSHIFT
         *                        * 128 * Rest2 rate (default 100 ms)
         */
        maxtime = 255 * 128 * CONFIG_PMW3610_REST2_SAMPLE_TIME_MS;
        mintime = 128 * CONFIG_PMW3610_REST2_SAMPLE_TIME_MS;
        break;

    default:
        LOG_ERR("Not supported");
        return -ENOTSUP;
    }

    if ((time > maxtime) || (time < mintime)) {
        LOG_WRN("Downshift time %u out of range", time);
        return -EINVAL;
    }

    __ASSERT_NO_MSG((mintime > 0) && (maxtime / mintime <= UINT8_MAX));

    /* Convert time to register value */
    uint8_t value = time / mintime;

    LOG_INF("Set downshift time to %u ms (reg value 0x%x)", time, value);

    int err = reg_write(dev, reg_addr, value);
    if (err) {
        LOG_ERR("Failed to change downshift time");
    }

    return err;
}

static void set_interrupt(const struct device *dev, const bool en) {
    const struct pixart_config *config = dev->config;
    struct pixart_data *data = dev->data;
    gpio_flags_t mode = GPIO_INT_DISABLE;
    if (en) {
        mode = data->edge_irq ? GPIO_INT_EDGE_TO_ACTIVE : GPIO_INT_LEVEL_ACTIVE;
    }
    int ret = gpio_pin_interrupt_configure_dt(&config->irq_gpio, mode);
    if (ret < 0) {
        LOG_ERR("can't set interrupt");
    }
    /* エッジ方式では、有効にした時点ですでに動きの信号が出ていると変化が来ないので、ここで拾う */
    if (en && data->edge_irq && gpio_pin_get_dt(&config->irq_gpio) > 0) {
        k_work_submit(&data->trigger_work);
    }
}

static int pmw3610_async_init_power_up(const struct device *dev) {
    LOG_INF("async_init_power_up");

    /* Reset spi port */
    spi_cs_ctrl(dev, false);
    spi_cs_ctrl(dev, true);

    /* not required in datashet, but added any way to have a clear state */
    return reg_write(dev, PMW3610_REG_POWER_UP_RESET, PMW3610_POWERUP_CMD_RESET);
}

static int pmw3610_async_init_clear_ob1(const struct device *dev) {
    LOG_INF("async_init_clear_ob1");

    return reg_write(dev, PMW3610_REG_OBSERVATION, 0x00);
}

static int pmw3610_async_init_check_ob1(const struct device *dev) {
    LOG_INF("async_init_check_ob1");

    uint8_t value;
    int err = reg_read(dev, PMW3610_REG_OBSERVATION, &value);
    if (err) {
        LOG_ERR("Can't do self-test");
        return err;
    }

    if ((value & 0x0F) != 0x0F) {
        LOG_ERR("Failed self-test (0x%x)", value);
        return -EINVAL;
    }

    err = check_product_id(dev);
    if (err) {
        LOG_ERR("Failed checking product id");
        return err;
    }

    return 0;
}

static int pmw3610_async_init_configure(const struct device *dev) {
    LOG_INF("async_init_configure");

    int err = 0;

    // clear motion registers first (required in datasheet)
    for (uint8_t reg = 0x02; (reg <= 0x05) && !err; reg++) {
        uint8_t buf[1];
        err = reg_read(dev, reg, buf);
    }

    // cpi
    if (!err) {
        err = set_cpi(dev, rt_cpi);
    }

    // set performace register: run mode, vel_rate, poshi_rate, poslo_rate
    if (!err) {
        err = reg_write(dev, PMW3610_REG_PERFORMANCE, performance_value());
        LOG_INF("Set performance register (reg value 0x%x)", performance_value());
    }

    // required downshift and rate registers
    if (!err) {
        err = set_downshift_time(dev, PMW3610_REG_RUN_DOWNSHIFT,
                                 CONFIG_PMW3610_RUN_DOWNSHIFT_TIME_MS);
    }
    if (!err) {
        err = set_sample_time(dev, PMW3610_REG_REST1_PERIOD, CONFIG_PMW3610_REST1_SAMPLE_TIME_MS);
    }
    if (!err) {
        err = set_downshift_time(dev, PMW3610_REG_REST1_DOWNSHIFT,
                                 CONFIG_PMW3610_REST1_DOWNSHIFT_TIME_MS);
    }

    // downshift time for each rest mode
#if CONFIG_PMW3610_REST2_DOWNSHIFT_TIME_MS > 0
    if (!err) {
        err = set_downshift_time(dev, PMW3610_REG_REST2_DOWNSHIFT,
                                 CONFIG_PMW3610_REST2_DOWNSHIFT_TIME_MS);
    }
#endif
#if CONFIG_PMW3610_REST2_SAMPLE_TIME_MS >= 10
    if (!err) {
        err = set_sample_time(dev, PMW3610_REG_REST2_PERIOD, CONFIG_PMW3610_REST2_SAMPLE_TIME_MS);
    }
#endif
#if CONFIG_PMW3610_REST3_SAMPLE_TIME_MS >= 10
    if (!err) {
        err = set_sample_time(dev, PMW3610_REG_REST3_PERIOD, CONFIG_PMW3610_REST3_SAMPLE_TIME_MS);
    }
#endif
    if (err) {
        LOG_ERR("Config the sensor failed");
        return err;
    }

    return 0;
}

// checked and keep
static void pmw3610_async_init(struct k_work *work) {
    struct k_work_delayable *work2 = (struct k_work_delayable *)work;
    struct pixart_data *data = CONTAINER_OF(work2, struct pixart_data, init_work);
    const struct device *dev = data->dev;

    LOG_INF("PMW3610 async init step %d", data->async_init_step);

    data->err = async_init_fn[data->async_init_step](dev);
    if (data->err) {
        LOG_ERR("PMW3610 initialization failed");
    } else {
        data->async_init_step++;

        if (data->async_init_step == ASYNC_INIT_STEP_COUNT) {
            data->ready = true; // sensor is ready to work
            LOG_INF("PMW3610 initialized");
            set_interrupt(dev, true);
        } else {
            k_work_schedule(&data->init_work, K_MSEC(async_init_delay[data->async_init_step]));
        }
    }
}

struct k_timer automouse_layer_timer;
static bool automouse_triggered = false;
static int automouse_active_layer; /* 実際に有効にしたレイヤー（途中で設定が変わっても、これを外す） */

static bool rt_automouse_no_timeout;
static pmw3610_motion_hook_t motion_hook;

static void activate_automouse_layer() {
    automouse_triggered = true;
    automouse_active_layer = rt_automouse_layer;
    zmk_keymap_layer_activate(automouse_active_layer, false);
    if (rt_automouse_no_timeout) {
        k_timer_stop(&automouse_layer_timer);
    } else {
        k_timer_start(&automouse_layer_timer, K_MSEC(rt_automouse_ms), K_NO_WAIT);
    }
}

static void deactivate_automouse_layer(struct k_timer *timer) {
    automouse_triggered = false;
    zmk_keymap_layer_deactivate(automouse_active_layer, false);
}

K_TIMER_DEFINE(automouse_layer_timer, deactivate_automouse_layer, NULL);

/* いちばん上で有効なレイヤーの ID。
 * zmk_keymap_highest_layer_active() は「並び順の位置」を返すが、レイヤーを有効にする関数や
 * デバイスツリー・設定アプリのレイヤー番号は「ID」。設定アプリでレイヤーを並べ替えると両者がずれるので、ID にそろえる */
static zmk_keymap_layer_id_t highest_layer_id(void) {
    return zmk_keymap_layer_index_to_id(zmk_keymap_highest_layer_active());
}

/* 動いたときにオートマウスレイヤーへ移るか */
static bool automouse_should_activate(int16_t movement_size) {
    return rt_automouse_layer > 0 && rt_automouse_on &&
           (automouse_triggered || highest_layer_id() != rt_automouse_layer) &&
           movement_size > rt_am_threshold;
}

int ball_action_idx = -1;
static enum pixart_input_mode get_input_mode_for_current_layer(const struct device *dev) {
    const struct pixart_config *config = dev->config;
    uint8_t curr_layer = highest_layer_id();
    ball_action_idx = -1;
    uint8_t sm = curr_layer < 16 ? (rt_scroll_modes >> (2 * curr_layer)) & 3 : 0;
    if (sm) {
        scroll_axis = sm;
        return SCROLL;
    }
    for (size_t i = 0; i < config->snipe_layers_len; i++) {
        if (curr_layer == config->snipe_layers[i]) {
            return SNIPE;
        }
    }
    for (size_t i = 0; i < config->ball_actions_len; i++) {
        for (size_t j = 0; j < config->ball_actions[i]->layers_len; j++) {
            if (curr_layer == config->ball_actions[i]->layers[j]) {
                ball_action_idx = i;
                return BALL_ACTION;
            }
        }
    }
    return MOVE;
}

static int pmw3610_report_data(const struct device *dev) {
    struct pixart_data *data = dev->data;
    uint8_t buf[PMW3610_BURST_SIZE];

    if (unlikely(!data->ready)) {
        LOG_WRN("Device is not initialized yet");
        return -EBUSY;
    }

    int32_t dividor;
    enum pixart_input_mode input_mode = get_input_mode_for_current_layer(dev);
    bool input_mode_changed = data->curr_mode != input_mode;
    switch (input_mode) {
    case MOVE:
        set_cpi_if_needed(dev, rt_cpi);
        dividor = CONFIG_PMW3610_CPI_DIVIDOR;
        break;
    case SCROLL:
        set_cpi_if_needed(dev, rt_cpi);
        if (input_mode_changed) {
            data->scroll_delta_x = 0;
            data->scroll_delta_y = 0;
        }
        dividor = 1; // this should be handled with the ticks rather than dividors
        break;
    case SNIPE:
        set_cpi_if_needed(dev, CONFIG_PMW3610_SNIPE_CPI);
        dividor = CONFIG_PMW3610_SNIPE_CPI_DIVIDOR;
        break;
    case BALL_ACTION:
        set_cpi_if_needed(dev, rt_cpi);
        if (input_mode_changed) {
            data->ball_action_delta_x = 0;
            data->ball_action_delta_y = 0;
        }
        dividor = 1;
        break;
    default:
        return -ENOTSUP;
    }

    data->curr_mode = input_mode;

    int16_t x = 0;
    int16_t y = 0;


    int err = motion_burst_read(dev, buf, sizeof(buf));
    if (err) {
        return err;
    }

    int16_t raw_x =
        TOINT16((buf[PMW3610_X_L_POS] + ((buf[PMW3610_XY_H_POS] & 0xF0) << 4)), 12) / dividor;
    int16_t raw_y =
        TOINT16((buf[PMW3610_Y_L_POS] + ((buf[PMW3610_XY_H_POS] & 0x0F) << 8)), 12) / dividor;

    /* 取り付けの向き（実行中に変えられる。各向きの計算は CONFIG_PMW3610_ORIENTATION_* と同じ） */
    switch (rt_orientation) {
    case 1: /* 90° */
        x = raw_y;
        y = -raw_x;
        break;
    case 2: /* 180° */
        x = raw_x;
        y = -raw_y;
        break;
    case 3: /* 270° */
        x = -raw_y;
        y = raw_x;
        break;
    default: /* 0° */
        x = -raw_x;
        y = raw_y;
        break;
    }

    if (IS_ENABLED(CONFIG_PMW3610_INVERT_X)) {
        x = -x;
    }

    if (IS_ENABLED(CONFIG_PMW3610_INVERT_Y)) {
        y = -y;
    }

    /* センサーの見え方を記録する（SQUAL = 面の特徴の多さ、シャッター = 露光の長さ） */
    uint8_t squal = buf[PMW3610_SQUAL_POS];
    uint16_t shutter =
        ((uint16_t)(buf[PMW3610_SHUTTER_H_POS] & 0x01) << 8) + buf[PMW3610_SHUTTER_L_POS];
    data->q_squal = squal;
    data->q_shutter = shutter;
    if (data->q_reads == 0 || squal < data->q_squal_min) {
        data->q_squal_min = squal;
    }
    if (data->q_reads == 0 || squal > data->q_squal_max) {
        data->q_squal_max = squal;
    }
    if (data->q_reads == 0 || shutter > data->q_shutter_max) {
        data->q_shutter_max = shutter;
    }
    data->q_reads++;

    /* 賢い補正。データシートの疑似コード：シャッターの上位バイトが 0 で、
     *   下位バイト < 45（明るい面）→ 0x32 に 0x00（"Smart enable"）
     *   下位バイト > 45（暗い面）  → 0x32 に 0x80（"Smart disable"）
     * 対象の面の例として、データシートは御影石やタイルを挙げている */
    {
        uint8_t sh_hi = buf[PMW3610_SHUTTER_H_POS] & 0x01, sh_lo = buf[PMW3610_SHUTTER_L_POS];
        bool want_disable = data->sw_smart_flag;
        switch (rt_smart_mode) {
        case 1:
            if (data->sw_smart_flag && sh_hi == 0 && sh_lo < 45) {
                want_disable = false;
            } else if (!data->sw_smart_flag && sh_hi == 0 && sh_lo > 45) {
                want_disable = true;
            }
            break;
        case 2:
            want_disable = false;
            break;
        case 3:
            want_disable = true;
            break;
        default:
            break;
        }
        /* 書くのは、状態が変わるときと、固定のモードでまだ一度も書いていないときだけ */
        bool changed = want_disable != data->sw_smart_flag;
        bool first_forced = rt_smart_mode >= 2 && data->smart_state == 0;
        uint8_t want_state = want_disable ? 2 : 1;
        if (rt_smart_mode != 0 && (changed || first_forced)) {
            reg_write(dev, 0x32, want_disable ? 0x80 : 0x00);
            data->sw_smart_flag = want_disable;
            data->smart_state = want_state;
        }
    }

    /* 見え方が悪いときの動きは捨てる（ボールが浮いた・離れすぎたときのブレ対策） */
    if (rt_squal_min > 0 && squal < rt_squal_min && (x != 0 || y != 0)) {
        data->q_dropped++;
        x = 0;
        y = 0;
    }

    /* 小さな動きのフィルター（触っていないときのじわじわ・ぶるぶるした動き対策）
     *  止まっている状態：0.15 秒ごとの合計がしきい値を超えたら、ためた分をまとめて通して「動いている」に
     *  動いている状態：そのまま通す。ただし 0.15 秒の正味の動き（行って戻った分は打ち消し）が
     *                  しきい値以下なら「止まっている」に戻す */
    if (rt_jitter > 0 && (x != 0 || y != 0)) {
        int64_t now = k_uptime_get();
        bool moving = (now - data->jit_last_pass_ms) <= JITTER_HOLD_MS;
        if (now - data->jit_start_ms > JITTER_WINDOW_MS) {
            if (moving && abs(data->jit_acc_x) + abs(data->jit_acc_y) <= rt_jitter) {
                moving = false;
                data->jit_last_pass_ms = now - JITTER_HOLD_MS - 1;
            }
            data->jit_start_ms = now;
            data->jit_acc_x = 0;
            data->jit_acc_y = 0;
        }
        data->jit_acc_x += x;
        data->jit_acc_y += y;
        if (moving) {
            data->jit_last_pass_ms = now;
        } else if (abs(data->jit_acc_x) + abs(data->jit_acc_y) > rt_jitter) {
            x = CLAMP(data->jit_acc_x, INT16_MIN, INT16_MAX);
            y = CLAMP(data->jit_acc_y, INT16_MIN, INT16_MAX);
            data->jit_start_ms = now;
            data->jit_acc_x = 0;
            data->jit_acc_y = 0;
            data->jit_last_pass_ms = now;
        } else {
            x = 0;
            y = 0;
        }
    }

#ifdef CONFIG_PMW3610_POLLING_RATE_125_SW
    int64_t curr_time = k_uptime_get();
    if (rt_report_250) {
        /* まとめずにそのまま送る。まとめかけの分があれば足す */
        x += data->last_x;
        y += data->last_y;
        data->last_poll_time = 0;
        data->last_x = 0;
        data->last_y = 0;
    } else if (data->last_poll_time == 0 || curr_time - data->last_poll_time > 128) {
        data->last_poll_time = curr_time;
        data->last_x = x;
        data->last_y = y;
        return 0;
    } else {
        x += data->last_x;
        y += data->last_y;
        data->last_poll_time = 0;
        data->last_x = 0;
        data->last_y = 0;
    }
#endif

    if ((x != 0 || y != 0) && motion_hook != NULL &&
        motion_hook(&x, &y, input_mode == MOVE || input_mode == SNIPE)) {
        return err; /* 設定モジュールが使った（ボールのモード・ジェスチャーなど） */
    }

    if (x != 0 || y != 0) {
        if (input_mode == MOVE || input_mode == SNIPE) {
            if (input_mode == MOVE && automouse_should_activate(abs(x) + abs(y))) {
                activate_automouse_layer();
            }
            input_report_rel(dev, INPUT_REL_X, x, false, K_FOREVER);
            input_report_rel(dev, INPUT_REL_Y, y, true, K_FOREVER);
        } else if (input_mode == SCROLL) {
            /* 縦だけ・横だけのレイヤーでは、もう一方の向きの動きは使わない */
            if (scroll_axis != PMW3610_SCROLL_H_ONLY) {
                data->scroll_delta_y += y;
            }
            if (scroll_axis != PMW3610_SCROLL_V_ONLY) {
                data->scroll_delta_x += x;
            }
            if (abs(data->scroll_delta_y) > rt_scroll_tick) {
                input_report_rel(dev, INPUT_REL_WHEEL,
                                 data->scroll_delta_y > 0 ? PMW3610_SCROLL_Y_NEGATIVE : PMW3610_SCROLL_Y_POSITIVE,
                                 true, K_FOREVER);
                data->scroll_delta_x = 0;
                data->scroll_delta_y = 0;
            } else if (abs(data->scroll_delta_x) > rt_scroll_tick) {
                input_report_rel(dev, INPUT_REL_HWHEEL,
                                 data->scroll_delta_x > 0 ? PMW3610_SCROLL_X_NEGATIVE : PMW3610_SCROLL_X_POSITIVE,
                                 true, K_FOREVER);
                data->scroll_delta_x = 0;
                data->scroll_delta_y = 0;
            }
        } else if (input_mode == BALL_ACTION) {
            data->ball_action_delta_x += x;
            data->ball_action_delta_y += y;

            const struct pixart_config *config = dev->config;

            if(ball_action_idx != -1) {
                const struct ball_action_cfg action_cfg = *config->ball_actions[ball_action_idx];

                LOG_DBG("invoking ball action [%d], layer=%d", ball_action_idx, zmk_keymap_highest_layer_active());

                struct zmk_behavior_binding_event event = {
                    .position = INT32_MAX,
                    .timestamp = k_uptime_get(),
#if IS_ENABLED(CONFIG_ZMK_SPLIT)
                    .source = ZMK_POSITION_STATE_CHANGE_SOURCE_LOCAL,
#endif

                };

                // determine which binding to invoke
                int idx = -1;
                if(abs(data->ball_action_delta_x) > action_cfg.tick) {
                    idx = data->ball_action_delta_x > 0 ? 0 : 1;
                } else if(abs(data->ball_action_delta_y) > action_cfg.tick) {
                    idx = data->ball_action_delta_y > 0 ? 3 : 2;
                }

                if(idx != -1) {
                    zmk_behavior_queue_add(&event, action_cfg.bindings[idx], true, action_cfg.tap_ms);
                    zmk_behavior_queue_add(&event, action_cfg.bindings[idx], false, action_cfg.wait_ms);

                    data->ball_action_delta_x = 0;
                    data->ball_action_delta_y = 0;
                }
            }
        }
    }

    return err;
}

static void pmw3610_gpio_callback(const struct device *gpiob, struct gpio_callback *cb,
                                  uint32_t pins) {
    struct pixart_data *data = CONTAINER_OF(cb, struct pixart_data, irq_gpio_cb);
    const struct device *dev = data->dev;

    data->irq_count++;
    set_interrupt(dev, false);

    // submit the real handler work
    k_work_submit(&data->trigger_work);
}

static void pmw3610_work_callback(struct k_work *work) {
    struct pixart_data *data = CONTAINER_OF(work, struct pixart_data, trigger_work);
    const struct device *dev = data->dev;

    data->last_report_err = pmw3610_report_data(dev);
    data->report_count++;
    set_interrupt(dev, true);
}

static int pmw3610_init_irq(const struct device *dev) {
    LOG_INF("Configure irq...");

    int err;
    struct pixart_data *data = dev->data;
    const struct pixart_config *config = dev->config;

    // check readiness of irq gpio pin
    if (!device_is_ready(config->irq_gpio.port)) {
        LOG_ERR("IRQ GPIO device not ready");
        return -ENODEV;
    }

    // init the irq pin
    err = gpio_pin_configure_dt(&config->irq_gpio, GPIO_INPUT);
    if (err) {
        LOG_ERR("Cannot configure IRQ GPIO");
        return err;
    }

    // setup and add the irq callback associated
    gpio_init_callback(&data->irq_gpio_cb, pmw3610_gpio_callback, BIT(config->irq_gpio.pin));

    err = gpio_add_callback(config->irq_gpio.port, &data->irq_gpio_cb);
    if (err) {
        LOG_ERR("Cannot add IRQ GPIO callback");
    }

    LOG_INF("Configure irq done");

    return err;
}

static int pmw3610_init(const struct device *dev) {
    rt_dev = dev;
    LOG_INF("Start initializing...");

    struct pixart_data *data = dev->data;
    const struct pixart_config *config = dev->config;
    int err;

    // init device pointer
    data->dev = dev;

    // init smart algorithm flag;
    data->sw_smart_flag = false;

    // init trigger handler work
    k_work_init(&data->trigger_work, pmw3610_work_callback);

    // check readiness of cs gpio pin and init it to inactive
    if (!device_is_ready(config->cs_gpio.port)) {
        LOG_ERR("SPI CS device not ready");
        return -ENODEV;
    }

    err = gpio_pin_configure_dt(&config->cs_gpio, GPIO_OUTPUT_INACTIVE);
    if (err) {
        LOG_ERR("Cannot configure SPI CS GPIO");
        return err;
    }

    // init irq routine
    err = pmw3610_init_irq(dev);
    if (err) {
        return err;
    }

    // Setup delayable and non-blocking init jobs, including following steps:
    // 1. power reset
    // 2. upload initial settings
    // 3. other configs like cpi, downshift time, sample time etc.
    // The sensor is ready to work (i.e., data->ready=true after the above steps are finished)
    k_work_init_delayable(&data->init_work, pmw3610_async_init);

    k_work_schedule(&data->init_work, K_MSEC(async_init_delay[data->async_init_step]));

    return err;
}


#define TRANSFORMED_BINDINGS(n)                                                                    \
    { LISTIFY(DT_PROP_LEN(n, bindings), ZMK_KEYMAP_EXTRACT_BINDING, (, ), n) }

#define BALL_ACTIONS_INST(n)                                                                       \
    static struct zmk_behavior_binding                                                             \
        ball_action_config_##n##_bindings[DT_PROP_LEN(n, bindings)] = TRANSFORMED_BINDINGS(n);     \
                                                                                                   \
    static struct ball_action_cfg ball_action_cfg_##n = {                                          \
        .bindings_len = DT_PROP_LEN(n, bindings),                                                  \
        .bindings = ball_action_config_##n##_bindings,                                             \
        .layers = DT_PROP(n, layers),                                                              \
        .layers_len = DT_PROP_LEN(n, layers),                                                      \
        .tick = DT_PROP_OR(n, tick, CONFIG_PMW3610_BALL_ACTION_TICK),                              \
        .wait_ms = DT_PROP_OR(n, wait_ms, 0),                                                      \
        .tap_ms = DT_PROP_OR(n, tap_ms, 0),                                                        \
    };


DT_INST_FOREACH_CHILD(0, BALL_ACTIONS_INST)

#define BALL_ACTIONS_ITEM(n) &ball_action_cfg_##n,
#define BALL_ACTIONS_UTIL_ONE(n) 1 +

#define BALL_ACTIONS_LEN (DT_INST_FOREACH_CHILD(0, BALL_ACTIONS_UTIL_ONE) 0)

#define PMW3610_DEFINE(n)                                                                          \
    static struct pixart_data data##n;                                                             \
    static int32_t scroll_layers##n[] = DT_PROP(DT_DRV_INST(n), scroll_layers);                    \
    static int32_t snipe_layers##n[] = DT_PROP(DT_DRV_INST(n), snipe_layers);                      \
    static struct ball_action_cfg *ball_actions[] = {DT_INST_FOREACH_CHILD(0, BALL_ACTIONS_ITEM)}; \
    static const struct pixart_config config##n = {                                                \
        .irq_gpio = GPIO_DT_SPEC_INST_GET(n, irq_gpios),                                           \
        .bus =                                                                                     \
            {                                                                                      \
                .bus = DEVICE_DT_GET(DT_INST_BUS(n)),                                              \
                .config =                                                                          \
                    {                                                                              \
                        .frequency = DT_INST_PROP(n, spi_max_frequency),                           \
                        .operation =                                                               \
                            SPI_WORD_SET(8) | SPI_TRANSFER_MSB | SPI_MODE_CPOL | SPI_MODE_CPHA,    \
                        .slave = DT_INST_REG_ADDR(n),                                              \
                    },                                                                             \
            },                                                                                     \
        .cs_gpio = SPI_CS_GPIOS_DT_SPEC_GET(DT_DRV_INST(n)),                                       \
        .scroll_layers = scroll_layers##n,                                                         \
        .scroll_layers_len = DT_PROP_LEN(DT_DRV_INST(n), scroll_layers),                           \
        .snipe_layers = snipe_layers##n,                                                           \
        .snipe_layers_len = DT_PROP_LEN(DT_DRV_INST(n), snipe_layers),                             \
        .ball_actions = ball_actions,                                                              \
        .ball_actions_len = BALL_ACTIONS_LEN,                                                      \
    };                                                                                             \
                                                                                                   \
    DEVICE_DT_INST_DEFINE(n, pmw3610_init, NULL, &data##n, &config##n, POST_KERNEL,                \
                          CONFIG_SENSOR_INIT_PRIORITY, NULL);

DT_INST_FOREACH_STATUS_OKAY(PMW3610_DEFINE)

/* ------------------------------------------------------------------------- */
/* 診断用の関数（pmw3610_diag.h）                                            */
/* ------------------------------------------------------------------------- */
#include <pmw3610_diag.h>

int pmw3610_diag_get(const struct device *dev, struct pmw3610_diag *d) {
    struct pixart_data *data = dev->data;
    const struct pixart_config *config = dev->config;
    d->init_step = data->async_init_step;
    d->init_err = data->err;
    d->ready = data->ready;
    d->product_id = data->product_id;
    d->irq_count = data->irq_count;
    d->report_count = data->report_count;
    d->last_report_err = data->last_report_err;
    d->motion_pin_active = gpio_pin_get_dt(&config->irq_gpio);
    d->edge_irq = data->edge_irq;
    return 0;
}

int pmw3610_diag_set_edge_irq(const struct device *dev, bool edge) {
    struct pixart_data *data = dev->data;
    set_interrupt(dev, false);
    data->edge_irq = edge;
    if (data->ready) {
        set_interrupt(dev, true);
    }
    return 0;
}

int pmw3610_diag_restart(const struct device *dev) {
    struct pixart_data *data = dev->data;
    set_interrupt(dev, false);
    data->sw_smart_flag = false; /* センサーを初期化し直すので 0x32 も初期値に戻る */
    data->smart_state = 0;
    data->ready = false;
    data->err = 0;
    data->async_init_step = 0;
    k_work_schedule(&data->init_work, K_MSEC(async_init_delay[0]));
    return 0;
}

/* ------------------------------------------------------------------------- */
/* 実行中の設定変更（pmw3610_runtime.h）                                     */
/* ------------------------------------------------------------------------- */
#include <pmw3610_runtime.h>

void pmw3610_runtime_set_cpi(uint32_t cpi) {
    if (cpi >= PMW3610_MIN_CPI && cpi <= PMW3610_MAX_CPI) {
        rt_cpi = cpi; /* 次に動きを読むときにセンサーへ反映される（set_cpi_if_needed） */
    }
}

void pmw3610_runtime_set_scroll_tick(uint32_t tick) {
    if (tick > 0) {
        rt_scroll_tick = tick;
    }
}

void pmw3610_runtime_set_smart_mode(uint8_t mode) {
    rt_smart_mode = mode <= 3 ? mode : 1; /* 次に動きを読むときに反映 */
}

void pmw3610_runtime_set_force_awake(bool on) {
    rt_force_awake = on;
    /* 起動済みならすぐ書く（設定アプリの命令はセンサーの読み取りと同じワークキューで動く）。
     * 起動前なら、起動処理の最後で書かれる */
    if (rt_dev && ((struct pixart_data *)rt_dev->data)->ready) {
        reg_write(rt_dev, PMW3610_REG_PERFORMANCE, performance_value());
    }
}

void pmw3610_runtime_set_squal_min(uint8_t squal_min) { rt_squal_min = squal_min; }

void pmw3610_runtime_set_jitter(uint8_t counts) { rt_jitter = counts; }

int pmw3610_diag_read_pixels(const struct device *dev, uint8_t *avg, uint8_t *max, uint8_t *min) {
    struct pixart_data *data = dev->data;
    if (!data->ready) {
        return -EBUSY;
    }
    /* 読むだけ（センサーの設定は変えない）。動きの読み取りと同じシステムのワークキューから呼ぶこと */
    int err = reg_read(dev, PMW3610_REG_PIX_AVG, avg);
    err = err ? err : reg_read(dev, PMW3610_REG_PIX_MAX, max);
    err = err ? err : reg_read(dev, PMW3610_REG_PIX_MIN, min);
    return err;
}

/* ---- センサーの画像（22×22）の取得。データシートの Frame Capture の手順どおり ---- */
int pmw3610_diag_capture_frame(const struct device *dev, uint8_t *pixels) {
    struct pixart_data *data = dev->data;
    const struct pixart_config *config = dev->config;
    if (!data->ready) {
        return -EBUSY;
    }
    /* 取得中は動きの読み取りを止める（取得後はセンサーの全体の初期化が必要） */
    set_interrupt(dev, false);
    data->ready = false;

    int err = reg_write(dev, PMW3610_REG_PERFORMANCE, 0xF1); /* 1. 休止モードを止める */
    if (!err) {
        err = _reg_write(dev, PMW3610_REG_SPI_CLK_ON_REQ, PMW3610_SPI_CLOCK_CMD_ENABLE); /* 2. */
        k_busy_wait(300);
    }
    if (!err) {
        err = _reg_write(dev, 0x32, 0x10); /* 3. テストクロックを入れる */
    }
    if (!err) {
        err = _reg_write(dev, PMW3610_REG_FRAME_GRAB, 0x80); /* 4. 画像の取得を始める */
    }
    if (!err) {
        k_msleep(10); /* 5. */
        /* 6〜7. BURST_READ を読み、そのまま 484 画素ぶん続けて読む */
        err = spi_cs_ctrl(dev, true);
        if (!err) {
            uint8_t reg = PMW3610_REG_MOTION_BURST;
            const struct spi_buf tx_buf = {.buf = &reg, .len = 1};
            const struct spi_buf_set tx = {.buffers = &tx_buf, .count = 1};
            err = spi_write_dt(&config->bus, &tx);
            if (!err) {
                k_busy_wait(T_SRAD_MOTBR);
                const struct spi_buf rx_buf = {.buf = pixels, .len = PMW3610_FRAME_PIXELS};
                const struct spi_buf_set rx = {.buffers = &rx_buf, .count = 1};
                err = spi_read_dt(&config->bus, &rx);
            }
            spi_cs_ctrl(dev, false);
            k_busy_wait(T_BEXIT);
        }
    }
    for (int i = 0; i < PMW3610_FRAME_PIXELS; i++) {
        pixels[i] &= 0x7F; /* 画素の値は下位7ビット */
    }
    /* 動きの読み取りに戻すには全体の初期化が必要（データシート） */
    pmw3610_diag_restart(dev);
    return err;
}

/* ---- レーザー関係のレジスタ（読むのはいつでも、切り替えは実験用の設定のときだけ） ---- */

static int page1_read_laser(const struct device *dev, uint8_t *vcsel, uint8_t *lsr) {
    int err = reg_write(dev, PMW3610_REG_SPI_PAGE0, PMW3610_PAGE_SELECT_1);
    if (!err) {
        err = reg_read(dev, PMW3610_P1_VCSEL_CTL, vcsel);
    }
    if (!err) {
        err = reg_read(dev, PMW3610_P1_LSR_CONTROL, lsr);
    }
    /* 失敗してもページ0に戻す */
    int err2 = reg_write(dev, PMW3610_REG_SPI_PAGE0, PMW3610_PAGE_SELECT_0);
    return err ? err : err2;
}

int pmw3610_laser_get(const struct device *dev, struct pmw3610_laser *l) {
    struct pixart_data *data = dev->data;
    if (!data->ready) {
        return -EBUSY;
    }
    uint8_t motion = 0;
    int err = page1_read_laser(dev, &l->vcsel_ctl, &l->lsr_control);
    if (!err) {
        err = reg_read(dev, PMW3610_REG_MOTION, &motion);
    }
    l->lp_valid = !!(motion & PMW3610_MOTION_LP_VALID);
    l->fault = !!(motion & PMW3610_MOTION_LSR_FAULT);
    l->experiment = IS_ENABLED(CONFIG_PMW3610_LASER_EXPERIMENT);
    return err;
}

#if IS_ENABLED(CONFIG_PMW3610_LASER_EXPERIMENT)
static int page1_write_laser(const struct device *dev, uint8_t vcsel, uint8_t lsr) {
    const uint8_t addr[] = {PMW3610_REG_SPI_PAGE0, PMW3610_P1_VCSEL_CTL, PMW3610_P1_LSR_CONTROL,
                            PMW3610_REG_SPI_PAGE0};
    const uint8_t val[] = {PMW3610_PAGE_SELECT_1, vcsel, lsr, PMW3610_PAGE_SELECT_0};
    return burst_write(dev, addr, val, ARRAY_SIZE(addr));
}

int pmw3610_laser_set_rbin(const struct device *dev, bool r_bin_sel_reg, bool compl_rbin_sel) {
    struct pixart_data *data = dev->data;
    if (!data->ready) {
        return -EBUSY;
    }
    uint8_t vcsel, lsr;
    int err = page1_read_laser(dev, &vcsel, &lsr);
    if (err) {
        return err;
    }
    /* 説明のある2ビットだけを変える。ほかのビット（予約）は読んだ値のまま。レーザーを止めるビットは必ず 0 */
    uint8_t new_vcsel = (vcsel & ~PMW3610_COMPL_RBIN_SEL) | (compl_rbin_sel ? PMW3610_COMPL_RBIN_SEL : 0);
    uint8_t new_lsr = (lsr & ~(PMW3610_R_BIN_SEL_REG | PMW3610_LASER_DISABLE)) |
                      (r_bin_sel_reg ? PMW3610_R_BIN_SEL_REG : 0);
    LOG_WRN("EXPERIMENT: laser bits VCSEL_CTL 0x%02x->0x%02x LSR_CONTROL 0x%02x->0x%02x", vcsel,
            new_vcsel, lsr, new_lsr);
    err = page1_write_laser(dev, new_vcsel, new_lsr);
    if (err) {
        return err;
    }
    k_msleep(20);
    /* レーザーの異常・出力無効が出たら、すぐ元の値に戻す */
    uint8_t motion = 0;
    err = reg_read(dev, PMW3610_REG_MOTION, &motion);
    if (err || (motion & PMW3610_MOTION_LSR_FAULT) || !(motion & PMW3610_MOTION_LP_VALID)) {
        LOG_ERR("EXPERIMENT: laser fault/invalid after change (motion 0x%02x), reverting", motion);
        page1_write_laser(dev, vcsel, lsr);
        return -EIO;
    }
    return 0;
}
#endif

int pmw3610_diag_take_quality(const struct device *dev, struct pmw3610_quality *q) {
    struct pixart_data *data = dev->data;
    unsigned int key = irq_lock(); /* 動きの読み取り（ワークキュー）と取り合わないように */
    q->squal = data->q_squal;
    q->shutter = data->q_shutter;
    q->squal_min = data->q_squal_min;
    q->squal_max = data->q_squal_max;
    q->shutter_max = data->q_shutter_max;
    q->reads = data->q_reads;
    q->dropped = data->q_dropped;
    q->smart_state = data->smart_state;
    data->q_reads = 0;
    data->q_dropped = 0;
    irq_unlock(key);
    return 0;
}

void pmw3610_runtime_set_automouse(bool on, uint32_t timeout_ms) {
    rt_automouse_ms = timeout_ms;
    rt_automouse_on = on;
    if (!on && automouse_triggered) {
        k_timer_stop(&automouse_layer_timer);
        deactivate_automouse_layer(&automouse_layer_timer);
    }
}

void pmw3610_runtime_set_automouse_layer(int layer) {
    if (layer == rt_automouse_layer) {
        return;
    }
    if (automouse_triggered) { /* 前のレイヤーに入ったままにしない */
        k_timer_stop(&automouse_layer_timer);
        deactivate_automouse_layer(&automouse_layer_timer);
    }
    rt_automouse_layer = layer;
}

void pmw3610_runtime_set_scroll_modes(uint32_t modes) { rt_scroll_modes = modes; }

void pmw3610_runtime_set_orientation(uint8_t quarter_turns) { rt_orientation = quarter_turns & 3; }

void pmw3610_runtime_set_automouse_threshold(uint16_t threshold) { rt_am_threshold = threshold; }

void pmw3610_runtime_set_report_250(bool on) { rt_report_250 = on; }

void pmw3610_runtime_set_motion_hook(pmw3610_motion_hook_t hook) { motion_hook = hook; }

void pmw3610_runtime_set_automouse_no_timeout(bool on) {
    rt_automouse_no_timeout = on;
    if (automouse_triggered) {
        if (on) {
            k_timer_stop(&automouse_layer_timer);
        } else {
            k_timer_start(&automouse_layer_timer, K_MSEC(rt_automouse_ms), K_NO_WAIT);
        }
    }
}

bool pmw3610_runtime_automouse_active(void) { return automouse_triggered; }

void pmw3610_runtime_automouse_exit(void) {
    if (automouse_triggered) {
        k_timer_stop(&automouse_layer_timer);
        deactivate_automouse_layer(&automouse_layer_timer);
    }
}
