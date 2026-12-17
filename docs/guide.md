# mculink 詳細ガイド

このファイルは使い方・設計・配線・レーン配置・API の詳細をまとめたものです。
概要とビルド手順は [README](../README.md) を参照してください。

MCU 同士を、片方向の SPI 転送を 2 本（1 本ずつ逆方向）組み合わせてつなぐための小さな C ライブラリです。
Dual / Quad / Octal / 16bit 幅（X16）の SPI 風転送と、8bit パラレルの DVP 風転送にも対応します。
スレーブ側は「受信専用」、マスター側は「送信専用」に振り切ることで、クロックの向きを 1 方向に固定し、
異なるクロックの MCU 同士でも非同期の全二重通信にします。

- 依存なしの C11 コア（SPI 周辺そのものはポートドライバとして分離）
- malloc なし。送信リングと受信フレームバッファは呼び出し側が用意
- SLIP 風のフレーム化（`0x7E` 区切り、`0x7D` エスケープ）と CRC-32
- HELLO / HELLO_ACK による MTU ネゴシエーション、PING / PONG のキープアライブ
- オプションのハードウェアフロー制御 2 本（受信準備のしきい値にヒステリシス）
- ソフトウェアポート（GPIO フック）を同梱。どの MCU でも GPIO 読み書きだけで全幅モードを試せる

> 現状: コア、ソフトウェアポート、RP2040/RP2350 ポート（PIO とネイティブ SPI）、
> CH32V / STM32 / AT32 のレジスタ SPI ポート、ESP32（ESP-IDF）ポート、
> CVITEK スモールコア（Milk-V Duo/Duo 256M/Duo S）ポート、
> Luckfox（Linux spidev）ポート、AG32 ファブリック用 RTL（X1〜X16）と
> C レジスタポートを実装済み。
> RP2350B2 実機で PIO の X1/X2/X4/X8（SPI モード 0〜3、両方向）、`reverse_lanes`、
> DVP8 ループバック、全二重 X4 リンク（モード 0〜3）、ネイティブ SPI の TX/RX
> （X1、8/16bit、モード 0〜3、PIO 相手のループバック）を確認済み。
> PIO のピンは GP47 を除く GP0〜46 を内部ループバックで確認済み（GP47 はボードの
> PSRAM CS）。それ以外のポートと RP2040 はビルド確認のみ（実機は未確認）。

## 設計の考え方

```
   MCU A (上位)                               MCU B (上位)
  ┌─────────────┐  SCK/D[W-1:0] (A→B)  ┌─────────────┐
  │ SPI TX      │ ───────────────────▶ │ SPI RX      │
  │ (master TX) │                      │ (slave RX)  │
  │             │ ◀─────────────────── │             │
  │ SPI RX      │  SCK/D[W-1:0] (B→A)  │ SPI TX      │
  │ (slave RX)  │                      │ (master TX) │
  │             │                      │             │
  │ RX_READY ───┼──▶ 相手の TX_READY    │             │
  │ TX_READY ◀──┼─── 相手の RX_READY ──┤             │
  └─────────────┘                      └─────────────┘
```

- **SPI を 2 本（マスター送信専用とスレーブ受信専用）**用意できる MCU なら、どの MCU でも同じ形でつながる。
- 送信はマスターがクロックを出すだけ。受信側はクロックを待つだけで、MISO/MOSI の双方向切り替えをしない。
- フロー制御線は `RX_READY`（受信側の空きあり）と `TX_READY`（相手の `RX_READY` を読む）の 2 本。
  つながなくても動くが、その場合は送信側が受信バッファの空きを保証できないので、レートを抑える。
- 8bit SPI の代わりに **DVP 風 8bit パラレル**（D[7:0] + PCLK、必要なら HREF/VSYNC）を受信専用側に使える。
- ライン幅（1/2/4/8/16）と 16bit 語の SPI は、コアの上では同じバイトストリームとして扱う。
  レーン配置は下の表のとおり固定で、全モードでバイトは MSB 先。

## 物理配線

1 方向は次の信号。2 方向分を対称に配線する。

| 信号 | 数 | 向き | 備考 |
|---|---:|---|---|
| SCK / PCLK | 1 | 送信側 → 受信側 | 送信マスターが生成。DVP では PCLK |
| D[W-1:0] | W | 送信側 → 受信側 | W = 1, 2, 4, 8, 16。DVP は 8 本（D[7:0]） |
| CS / SS | 0〜1 | 送信側 → 受信側 | 任意。ハードウェア SPI スレーブがフレーム区切りに使う。PIO 等では不要 |
| RX_READY | 1 | 受信側 → 送信側 | 任意。受信バッファの空きあり |
| TX_READY | 1 | 相手の RX_READY を受ける | 任意。上の線と対になる |

- フロー制御の 2 本は、A の `RX_READY` 出力を B の `TX_READY` 入力へ、B の `RX_READY` 出力を A の `TX_READY` 入力へつなぐ。
- DVP の HREF / VSYNC は任意。HREF は受信フックの `is_valid` でデータ有効ゲートに使い、VSYNC は `ml_soft_rx_reset()` を呼ぶ目安に使う。
- 片方向にだけデータを流す場合も、リンクの初期化には両方向の TX/RX ドライバを渡す
  （接続確立の HELLO を両方向でやり取りするため）。アプリが使わない方向は `ml_link_send()` を呼ばなければよい。

## レーン配置

バイト列は MSB 先のビット列として、W bit ずつのシンボルに切る。
シンボルの bit W-1 が最初のクロック、lane W-1 が同じ bit に対応する（lane k = bit k）。

| モード | 1 クロック | バイトの出し方（例: 0xA5 = 1010_0101） |
|---|---:|---|
| X1（通常 SPI） | 1bit | b7, b6, ..., b0 の順に 8 クロック |
| X2（Dual） | 2bit | 先頭 2bit（10）、01、10、01 の 4 クロック |
| X4（Quad） | 4bit | 先頭ニブル（1010）、次のニブル（0101）の 2 クロック |
| X8（Octal） | 8bit | 1 バイトを 1 クロック（lane7..0 = b7..b0） |
| X16 | 16bit | 2 バイトを 1 クロック（lane15..8 = 1 バイト目、lane7..0 = 2 バイト目） |
| DVP8 | 8bit | 1 バイトを PCLK 1 回で（lane7..0 = b7..b0） |

X16 で送信バイト数が奇数のとき、`flush()` が最後の 1 バイトを上位に置き下位 0 で 1 クロック送る。
受信側はフレームの外（旗と旗の間）の余分な 0 バイトを読み捨てるので壊れない。
X16 を途中で止めるときは、コアが送信リングの切れ目（フレーム境界）で `flush()` を呼ぶ。

## 使い方（ソフトウェアポートの例）

```c
#include "mculink.h"

/* GPIO フック（どの MCU でも、ピンを読み書きする関数を用意するだけ） */
static void tx_lanes(void *hw, uint32_t value, uint8_t lanes) { /* D[lanes-1:0] に出力 */ }
static void tx_clock(void *hw, bool level)                     { /* SCK/PCLK を出力 */ }
static uint32_t rx_lanes(void *hw, uint8_t lanes)              { /* D[lanes-1:0] を入力 */ }
static void flow_set(void *hw, bool ready)                     { /* RX_READY を出力 */ }
static bool flow_get(void *hw)                                 { /* TX_READY を入力 */ }

static uint8_t tx_ring[2048];
static uint8_t rx_frame[256];
static uint8_t rx_ring[512];
static ml_link_t link;

static void on_data(void *user, const uint8_t *p, size_t n,
                    const ml_rx_meta_t *meta) {
    (void)user; (void)meta;
    /* p は次の poll まで有効なだけ。必要ならコピーする */
    handle_packet(p, n);
}

void link_setup(void) {
    static ml_phy_config_t phy = {
        .iface = ML_IF_SPI_X1, .word_bits = 8, .clock_hz = 1000000, .spi_mode = 0,
    };
    static ml_soft_tx_t tx;
    static ml_soft_rx_t rx;
    static ml_soft_tx_hooks_t tx_hooks = {
        .hw = NULL, .write_lanes = tx_lanes, .write_clock = tx_clock,
    };
    static ml_soft_rx_hooks_t rx_hooks = {
        .hw = NULL, .read_lanes = rx_lanes, .is_valid = NULL,
    };
    ml_soft_tx_init(&tx, &phy, &tx_hooks);
    ml_soft_rx_init(&rx, &phy, &rx_hooks, rx_ring, sizeof(rx_ring));
    ml_tx_driver_t tx_drv = ml_soft_tx_driver(&tx);
    ml_rx_driver_t rx_drv = ml_soft_rx_driver(&rx);

    ml_link_config_t cfg = {
        .tx = &tx_drv, .rx = &rx_drv,
        .tx_buf = tx_ring, .tx_buf_size = sizeof(tx_ring),
        .rx_frame_buf = rx_frame, .rx_frame_buf_size = sizeof(rx_frame),
        .max_payload = 200,
        .hello_interval_ms = 20, .keepalive_ms = 100, .peer_timeout_ms = 500,
        .on_data = on_data, .user = NULL,
    };
    ml_link_init(&link, &cfg);
    ml_link_start(&link, now_ms());
}

void link_loop(void) {
    ml_link_poll(&link, now_ms());
    if (ml_link_state(&link) == ML_LINK_UP) {
        ml_link_send(&link, "hello", 5); /* 空きと MTU に収まれば OK */
    }
}
```

受信側のソフトウェアポートは、GPIO 割り込みや PIO から、サンプルエッジごとに
`ml_soft_rx_clock_isr(&rx)` を呼ぶ。ソフトウェアポートは 1 クロックずつ C でトグルするので遅い。
速度が必要なときは、同じ `ml_link_t` のまま `ml_tx_driver_t` / `ml_rx_driver_t` を MCU 専用のハードウェアポートに差し替える。

## API の概要

| API | 内容 |
|---|---|
| `ml_link_init()` | バッファとドライバを渡して初期化。MTU はバッファからも制限される |
| `ml_link_start()` / `ml_link_stop()` | ハンドシェイク開始／停止。`stop` はフロー線を止める |
| `ml_link_poll()` | RX 取り込み、制御フレーム、フロー線、TX 掃き出しを 1 回進める |
| `ml_link_send()` | DATA フレームを送信リングへ積む（非ブロッキング） |
| `ml_link_tx_space()` | いま積める最大ペイロード長 |
| `ml_link_state()` / `ml_link_stats()` | 状態と統計 |
| `ml_link_local_mtu()` / `ml_link_active_mtu()` | 自分の最大ペイロードと相手と合意した最大ペイロード |
| `ml_soft_tx_*` / `ml_soft_rx_*` | GPIO フックのソフトウェアポート |
| `ml_soft_flow_ops()` | 2 本のフロー線を GPIO フックで扱う `ml_flow_ops_t` |

## ビルド

```sh
cmake -S . -B build
cmake --build build
```

`mculink` はコアとソフトウェアポートを含む静的ライブラリ。`MCULINK_BUILD_SOFT_PORT=OFF` でコアだけにもできる。
公開ヘッダは `include/`、詳細仕様は [`docs/protocol.md`](protocol.md)、
MCU ごとのポート実装は [`docs/ports.md`](ports.md) を見る。

## ディレクトリ構成

```
include/mculink.h                 公開ヘッダの入口
include/mculink/ml_*.h            型・フレーム・リンク・ポート・ソフトポート
include/mculink/ml_port_rp2.h     RP2040/RP2350（PIO / ネイティブ SPI）
include/mculink/ml_port_ag32.h    AG32 ファブリック PHY のレジスタポート
src/core/                         CRC32、リング、フレーム、リンク状態機械
src/ports/soft/                   ソフトウェア GPIO ポート（全幅 + DVP）
src/ports/rp2/                    RP2040/RP2350 の PIO / ネイティブ SPI ポート
src/ports/spi_reg/                CH32V / STM32 / AT32 共通レジスタ SPI ポート
src/ports/cvitek/                 Milk-V スモールコア（SPI マスター TX + Octal RX）
src/ports/luckfox/                Luckfox Pico / Lyra（Linux spidev）
src/ports/esp32/                  ESP-IDF SPI ポート
src/ports/ag32/                   AG32 レジスタアクセス C ポート
rtl/ag32/                         AG32 ファブリック用 RTL（X1〜X16）
docs/protocol.md                  フレーム形式・状態機械・フロー制御
docs/ports.md                     ポート契約と対象 MCU ごとの実装メモ
```

RP2040/RP2350 ポートを使うときは Pico SDK のプロジェクトで
`-DMCULINK_RP2_PORT=ON` にして `mculink_rp2` にリンクする。AG32 は
`rtl/ag32/` の TX/RX PHY をファブリックへ置き、`ml_port_ag32.h` に
32bit レジスタの read/write コールバックを渡す。

## ライセンス

MIT。詳細は `LICENSE`。
