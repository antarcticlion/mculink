# mculink AG32 FPGA PHY（X1〜X16）

AG32（AG32VF303CCT など）の内蔵ファブリック向けに、mculink の送信専用マスター
（TX PHY）と受信専用スレーブ（RX PHY）を Verilog/SystemVerilog で実装したもの。
WIDTH パラメータで X1 / X2 / X4 / X8 / X16 を切り替える。見た目は SPI だが、
データは両方向で同じ MSB 先のビット列で、フラグメント化は上位の mculink が行う。

## ファイル

| ファイル | 内容 |
|---|---|
| `ml_ag32_fifo.sv` | 単一クロック同期 FIFO（非同期読み出し）。既定 16 バイト |
| `ml_ag32_packer.sv` | バイト列→WIDTH ビットシンボル。X16 の flush 0 詰め |
| `ml_spi_tx_core.sv` | WIDTH 本データ + SCK 出力。SPI モード 0〜3 |
| `ml_spi_rx_core.sv` | SCK 2 段同期・エッジ検出・シンボル→バイト・4 バイト小 FIFO |
| `ml_ag32_tx_phy.sv` | TX CSR + TX FIFO + packer + TX core |
| `ml_ag32_rx_phy.sv` | RX CSR + RX core + RX FIFO |

C 側は `include/mculink/ml_port_ag32.h` / `src/ports/ag32/ml_port_ag32.c` が
`ml_tx_driver_t` / `ml_rx_driver_t` に包む。レジスタは 32bit ワードアドレスで、
MCU との間は `read32` / `write32` コールバック（`ml_ag32_bus_t`）でつなぐ。

## レジスタ（32bit ワードアドレス）

### TX PHY（`ml_ag32_tx_phy #(WIDTH, FIFO_AW)`）

| addr | 名前 | 内容 |
|---:|---|---|
| 0 | CTRL | [0] enable、[1] flow_en、[2] cpol |
| 1 | CLKDIV | [15:0] half_div。SCK は 1 シンボル = 2×half_div + 4 clk 程度 |
| 2 | TXDATA | [7:0] を TX FIFO へ書く（write only） |
| 3 | STATUS | [0] empty、[1] full、[2] busy、[3] flush_pending |
| 4 | TXLEVEL | FIFO のバイト数 |
| 5 | CMD | [0] clear、[1] flush（X16 の端数バイトを 0 詰め） |

`flush` は FIFO が空になるのを待って packer に伝わる。FIFO に次のフレームの
バイトが残っている場合は、全部流れたあとに端数処理をする。

### RX PHY（`ml_ag32_rx_phy #(WIDTH, FIFO_AW)`）

| addr | 名前 | 内容 |
|---:|---|---|
| 0 | CTRL | [0] enable、[1] cpol、[2] cpha |
| 1 | RXTHRESH | [FIFO_AW:0] `rx_ready_o` を出すレベル上限（リセットは深さの半分） |
| 2 | RXDATA | [7:0] 先頭バイト。読むと FIFO から 1 バイト外す |
| 3 | STATUS | [0] empty、[1] full、[2] overflow、[3] rx_out_valid |
| 4 | RXLEVEL | FIFO のバイト数 |
| 5 | CMD | [0] clear（FIFO/core/overflow、write only） |

`rx_ready_o = enable && (RXLEVEL <= RXTHRESH)`。
RX core は外部 SCK を `clk` で 2 段同期するので、SCK は `clk` より十分遅くすること
（目安: SCK 周期 ≥ 4 clk サイクル）。`cpol == cpha` のとき立上りエッジ、
違うとき立下りエッジでサンプルする（SPI モード 0/1/2/3 に対応）。

## レーン配置とビット順

ソフトウェアポートと同じ。バイトは MSB 先、シンボルの bit k がデータ線 lane k。
X1 は 1 ビットずつ、X4 は上位ニブル→下位ニブル、X16 は 2 バイトを 1 シンボル
（1 バイト目が lane15..8）にする。

## 資源の見積もり

**実測ではなく RTL の構成からの机上見積もり**。AG32 の LUT4 / FF を前提とし、
Quartus/Supra での合成結果ではない。FIFO は TX/RX 各 1 個、既定の `FIFO_AW = 4`
（16 バイト）を FF で実装した場合。TX PHY と RX PHY の合計（1 方向リンクの両端のうち、
片側の MCU に置く送信+受信）。

| WIDTH | LUT4 目安（FF FIFO 16B） | FF 目安 | M9K | 備考 |
|---:|---:|---:|---:|---|
| X1 | 500〜600 | 400〜460 | 0 | |
| X2 | 510〜610 | 405〜470 | 0 | |
| X4 | 520〜630 | 415〜480 | 0 | |
| X8 | 540〜660 | 430〜500 | 0 | |
| X16 | 580〜720 | 460〜540 | 0 | |

- FF FIFO 16 バイトの内訳は、1 個あたり約 130 FF（16×8 の記憶 + ポインタ）と
  約 140〜160 LUT4（16:1 の読み出し mux が 8bit 分）。TX と RX で 2 個。
  `FIFO_AW = 3`（8 バイト）にすると 2 個で FF を約 130、LUT4 を約 150 減らせる。
- **M9K の FIFO に置き換える場合**は、TX/RX それぞれ 1 個（1024×8 が M9K 1 個に収まる）で
  **M9K 2 個**、LUT4 は約 200〜360、FF は約 140〜240 まで下がる見込み
  （M9K の同期読み出しに合わせた FIFO ラッパーに差し替える必要がある）。
- AG32 全体は LUT4 2,112 / FF 2,112 / M9K 4 個なので、FF FIFO の X16 でも
  おおよそ LUT4 の 3 割弱・FF の 2 割強を使う程度。M9K FIFO なら M9K を 2 個使う。
- 上表は `ml_ag32_tx_phy` と `ml_ag32_rx_phy` の合計で、ピン/RGMII ではない。
  FIFO を深くするほど FF FIFO の読み出し mux が LUT4 を食うため、
  深さ 32 バイト以上にするなら M9K FIFO への差し替えを勧める。
