# mculink

MCU 同士を、片方向の SPI 送信と片方向の SPI 受信の 2 本でつなぐ小さな C11 ライブラリです。
送信側はマスター専用、受信側はスレーブ専用に振り切ることでクロックの向きを一方向に固定し、
異なるクロックの MCU 同士でも非同期の全二重通信にします。

SPI は X1（通常）/ X2（Dual）/ X4（Quad）/ X8（Octal）/ X16 の幅、および 8bit パラレルの DVP 風転送に対応します。

## 特徴

- 依存なしの C11 コア（SPI 周辺はポートドライバとして分離）
- `malloc` なし。送信リングと受信フレームバッファは呼び出し側が用意
- SLIP 風のフレーム化と CRC-32、HELLO / HELLO_ACK による MTU ネゴシエーション、PING / PONG
- オプションのフロー制御 2 本（`RX_READY` / `TX_READY`、しきい値にヒステリシス）
- GPIO フックだけで全幅モードと DVP8 を試せるソフトウェアポートを同梱

## 対応ポート

| ポート | 内容 |
|---|---|
| ソフトウェア | GPIO フックで X1〜X16・DVP8。どの MCU でも試せる |
| RP2040 / RP2350 | PIO + DMA（X1〜X16・DVP8）とネイティブ SPI（X1、8/16bit） |
| CH32V / STM32 / AT32 | 共通レジスタ SPI ポート |
| ESP32 / ESP32-S3 | ESP-IDF SPI ポート |
| CVITEK | Milk-V Duo / Duo 256M / Duo S のスモールコア |
| Luckfox | Linux `spidev` ポート |
| AG32 | レジスタ C ポートとファブリック用 RTL（X1〜X16） |

実機確認は RP2350B2 のみです（PIO の X1/X2/X4/X8、SPI モード 0〜3、両方向、`reverse_lanes`、DVP8 ループバック、全二重 X4、ネイティブ SPI の TX/RX など）。RP2040 とその他のポートはビルド確認のみで、実機は未確認です。

## ビルド

CMake 3.16 以上と C11 対応の C コンパイラを使います。

```sh
cmake -S . -B build
cmake --build build
```

既定ではコアとソフトウェアポートを含む静的ライブラリ `mculink` を作ります。

| オプション | 既定 | 内容 |
|---|---|---|
| `MCULINK_BUILD_SOFT_PORT` | `ON` | ソフトウェア GPIO ポートを含める |
| `MCULINK_RP2_PORT` | `OFF` | RP2040/RP2350 ポート（Pico SDK のプロジェクト内で使用） |
| `MCULINK_LUCKFOX_PORT` | `OFF` | Luckfox の Linux `spidev` ポート |
| `MCULINK_WERROR` | `OFF` | 警告をエラーにする |

## 使い方

`#include "mculink.h"` で公開ヘッダを読み込み、`ml_link_t` に送受信ドライバとバッファを渡して使います。
GPIO フックを用意すれば、ソフトウェアポートだけで動かせます。

```cmake
add_subdirectory(mculink)
target_link_libraries(your_app PRIVATE mculink::mculink)
```

配線・レーン配置・ソフトウェアポートの実装例・API 一覧は [`docs/guide.md`](docs/guide.md) を参照してください。

## ドキュメント

- [`docs/guide.md`](docs/guide.md) — 使い方、物理配線、レーン配置、API の概要
- [`docs/protocol.md`](docs/protocol.md) — フレーム形式、状態機械、フロー制御の仕様
- [`docs/ports.md`](docs/ports.md) — ポートの契約と MCU ごとの実装メモ
- [`rtl/ag32/README.md`](rtl/ag32/README.md) — AG32 ファブリック用 RTL の説明

## ディレクトリ構成

```text
include/mculink.h   公開ヘッダの入口
include/mculink/    型・フレーム・リンク・ポートのヘッダ
src/core/           CRC32・リング・フレーム・リンク状態機械
src/ports/          各 MCU / Linux 向けポート
rtl/ag32/           AG32 ファブリック用 RTL（X1〜X16）
docs/               仕様・ポート・詳細ガイド
```

## ライセンス

MIT License。[`LICENSE`](LICENSE) を参照してください。
