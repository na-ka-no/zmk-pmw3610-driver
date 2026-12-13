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
