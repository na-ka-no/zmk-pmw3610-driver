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

/* センサーの見え方。前回の読み出し以降の値（読むと回数・最小最大はリセットされる） */
struct pmw3610_quality {
    uint8_t squal;        /* 最後の SQUAL（面の特徴の多さ。大きいほど良く見えている） */
    uint16_t shutter;     /* 最後のシャッター値（露光の長さ。大きいほど暗い・遠い） */
    uint8_t squal_min;
    uint8_t squal_max;
    uint16_t shutter_max;
    uint32_t reads;       /* 動きを読んだ回数（0 なら最小最大は無効） */
    uint32_t dropped;     /* 見え方が悪いとして捨てた回数 */
    uint8_t smart_state;  /* 賢い補正：0 = まだ書いていない、1 = 有効（0x00）、2 = 無効（0x80） */
};
int pmw3610_diag_take_quality(const struct device *dev, struct pmw3610_quality *q);

/* 今の画像の画素の値（平均・最大・最小。PIX_AVG / PIX_MAX / PIX_MIN レジスタ）。読むだけ。
 * センサーの動きの読み取りと同じスレッド（システムのワークキュー）から呼ぶこと */
int pmw3610_diag_read_pixels(const struct device *dev, uint8_t *avg, uint8_t *max, uint8_t *min);

/* レーザー関係のレジスタ（データシート PMS0003-PMW3610DM-SUDU-DS-R2.4）。
 * 読むのはいつでもできる。システムのワークキューから呼ぶこと */
struct pmw3610_laser {
    uint8_t vcsel_ctl;   /* 0x9E（ビット7 = COMPL_RBIN_SEL、説明なし） */
    uint8_t lsr_control; /* 0x9F（ビット7 = R_BIN_SEL_REG、説明なし／ビット0 = レーザー停止） */
    bool lp_valid;       /* MOTION ビット3：レーザー出力が有効 */
    bool fault;          /* MOTION ビット2：-VCSEL 端子の短絡 */
    bool experiment;     /* 切り替えができるファームか（CONFIG_PMW3610_LASER_EXPERIMENT） */
};
int pmw3610_laser_get(const struct device *dev, struct pmw3610_laser *l);

/* 実験用（CONFIG_PMW3610_LASER_EXPERIMENT のときだけある）。
 * 説明のない2ビットを切り替える。異常が出たら元に戻して -EIO。保存しない（センサーの再起動で戻る） */
int pmw3610_laser_set_rbin(const struct device *dev, bool r_bin_sel_reg, bool compl_rbin_sel);

/* センサーの画像（22×22 = 484 画素、各 0〜127）を取る。取得のあとセンサーを初期化し直すので、
 * 少しの間トラックボールが止まる。システムのワークキューから呼ぶこと */
#define PMW3610_FRAME_PIXEL_COUNT 484
int pmw3610_diag_capture_frame(const struct device *dev, uint8_t *pixels);
