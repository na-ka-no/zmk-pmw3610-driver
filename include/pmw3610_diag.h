/*
 * PMW3610 ドライバの診断用インターフェース（不具合の切り分け用）
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/device.h>

struct pmw3610_diag {
    int init_step;          /* 起動処理がどこまで進んだか（4 = 完了） */
    int init_err;           /* 起動処理のエラー（0 = なし） */
    bool ready;             /* 起動完了 */
    uint8_t product_id;     /* センサーから読んだ製品ID（0x3e なら通信できている） */
    uint32_t irq_count;     /* 動きの割り込みが来た回数 */
    uint32_t report_count;  /* 動きを読み取った回数 */
    int last_report_err;    /* 最後の読み取りのエラー */
    int motion_pin_active;  /* 動きの信号ピンが今「動きあり」か（1/0、負ならエラー） */
    bool edge_irq;          /* 割り込みの方式（true = エッジ） */
};

int pmw3610_diag_get(const struct device *dev, struct pmw3610_diag *d);
int pmw3610_diag_set_edge_irq(const struct device *dev, bool edge);
int pmw3610_diag_restart(const struct device *dev);
