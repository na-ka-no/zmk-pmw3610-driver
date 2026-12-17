/*
 * PMW3610 ドライバ：実行中に変更できる設定（設定アプリから使う）
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

/* センサーの解像度（CPI）。200〜3200 */
void pmw3610_runtime_set_cpi(uint32_t cpi);
/* スクロールレイヤーで1段スクロールするのに必要な移動量（小さいほど速い） */
void pmw3610_runtime_set_scroll_tick(uint32_t tick);
/* オートマウスレイヤーのオン/オフと、外れるまでの時間（ms） */
void pmw3610_runtime_set_automouse(bool on, uint32_t timeout_ms);
/* オートマウスレイヤーにするレイヤーの番号（0 以下 = 使わない）。初期値はデバイスツリーの automouse-layer */
#define PMW3610_RUNTIME_HAS_LAYERS 1
void pmw3610_runtime_set_automouse_layer(int layer);
/* スクロールにするレイヤーと向き。レイヤーごとに 2 ビット（レイヤー n は 2n ビット目から、16 レイヤーまで）。
 * 初期値はデバイスツリーの scroll-layers（すべて縦横） */
#define PMW3610_SCROLL_OFF 0
#define PMW3610_SCROLL_BOTH 1
#define PMW3610_SCROLL_V_ONLY 2
#define PMW3610_SCROLL_H_ONLY 3
void pmw3610_runtime_set_scroll_modes(uint32_t modes);
/* センサーの取り付けの向き：時計回りに 90° 単位（0 = 0°、1 = 90°、2 = 180°、3 = 270°）。
 * 初期値は CONFIG_PMW3610_ORIENTATION_*。INVERT_X / INVERT_Y はこのあとに効く */
#define PMW3610_RUNTIME_HAS_ORIENTATION 1
void pmw3610_runtime_set_orientation(uint8_t quarter_turns);
/* オートマウスレイヤーに入る動きの大きさ（センサーの読み取り 1 回分の |x|+|y| がこれより大きいと入る）。
 * 初期値は CONFIG_PMW3610_MOVEMENT_THRESHOLD */
#define PMW3610_RUNTIME_HAS_AM_THRESHOLD 1
void pmw3610_runtime_set_automouse_threshold(uint16_t threshold);
/* PC に送る回数を毎秒 250 回にする（false = 125 回）。CONFIG_PMW3610_POLLING_RATE_125_SW のときだけ効く
 * （センサーはどちらでも毎秒 250 回読んでいて、125 回のときは 2 回分をまとめて送る） */
#define PMW3610_RUNTIME_HAS_REPORT_RATE 1
void pmw3610_runtime_set_report_250(bool on);
/* 賢い補正（データシートの「表面の対応範囲を広げるアルゴリズム」）の動かし方。
 * 0 = 何もしない、1 = 自動（データシートどおり。明るい面で有効、暗い面で無効）、
 * 2 = 常に有効、3 = 常に無効。初期値は Kconfig（SMART_ALGORITHM なら 1） */
void pmw3610_runtime_set_smart_mode(uint8_t mode);
/* 休止モードに入らず常に起きている（PERFORMANCE の Force awake）。電池の減りが増える */
void pmw3610_runtime_set_force_awake(bool on);
/* SQUAL（見え方の良さ）がこれ未満の読み取りの動きを捨てる。0 = 捨てない */
void pmw3610_runtime_set_squal_min(uint8_t squal_min);
/* 止まった状態からの動き始めは、150ms 以内の合計がこの値を超えるまで通さない。0 = なし */
void pmw3610_runtime_set_jitter(uint8_t counts);

/* 動きを PC に送る前に見る関数（設定モジュールが登録する）。
 * x, y は書き換えてよい。true を返すと、その動きは使ったことにして送らない（オートマウスにも入らない）。
 * pointer: いまのレイヤーがポインタを動かすモード（スクロールでも、ボールの割り当てでもない）か */
#define PMW3610_RUNTIME_HAS_MOTION_HOOK 1
typedef bool (*pmw3610_motion_hook_t)(int16_t *x, int16_t *y, bool pointer);
void pmw3610_runtime_set_motion_hook(pmw3610_motion_hook_t hook);
/* オートマウスレイヤーの戻り方。
 * set_automouse_no_timeout(true) … 時間では戻らない（戻るキーやクリックで戻す）
 * automouse_active() … いまオートマウスで入っているか
 * automouse_exit() … いま入っていれば、すぐ戻る */
#define PMW3610_RUNTIME_HAS_AUTOMOUSE_EXIT 1
void pmw3610_runtime_set_automouse_no_timeout(bool on);
bool pmw3610_runtime_automouse_active(void);
void pmw3610_runtime_automouse_exit(void);
