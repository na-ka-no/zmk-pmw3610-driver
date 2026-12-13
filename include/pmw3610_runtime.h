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
