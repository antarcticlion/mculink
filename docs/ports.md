# ポート実装と対象 MCU

## 1. ポートの契約

コアは物理層を知らない。送信側は `ml_tx_driver_ops_t`、受信側は `ml_rx_driver_ops_t` を実装する。

### 送信ドライバ（SPI マスター送信専用 / DVP 送信側）

```c
typedef struct {
    size_t (*write)(void *ctx, const uint8_t *data, size_t len);
    void   (*flush)(void *ctx);
    void   (*poll)(void *ctx);          /* 任意 */
    bool   (*busy)(void *ctx);          /* 任意 */
    uint32_t (*capabilities)(void *ctx);/* 任意 */
} ml_tx_driver_ops_t;
```

- `write()`: `data` のうち受け取れたバイト数を返す。0 なら次回また呼ばれる。
  ハードウェア FIFO や DMA にコピーするだけなら 8〜16 バイトでもよいし、
  ソフトウェアポートのように同期送信して `len` 全部を返してもよい。
- `flush()`: コアの送信リングが空になった（フレーム境界）ときに呼ばれる。
  X16 の端数バイトの 0 詰め、CS を上げる、バースト終了の後始末をここで行う。
- `poll()`: DMA 完了処理など。コアの `ml_link_poll()` から毎回呼ばれる。
- `capabilities()`: `ML_CAP_*` のビットマスク。今のポートが設定中のモードを含めて返す。
- ドライバは DMA/FIFO の中身をコアのリングと共有しない。`write()` が受け取った時点で
  そのバイトはコアのリングから消える。

### 受信ドライバ（SPI スレーブ受信専用 / DVP 受信側）

```c
typedef struct {
    size_t (*read)(void *ctx, uint8_t *dst, size_t max);
    size_t (*free_space)(void *ctx);    /* 任意（フロー制御で使う） */
    size_t (*capacity)(void *ctx);      /* 任意（フロー制御のしきい値計算） */
    void   (*poll)(void *ctx);          /* 任意 */
    uint32_t (*capabilities)(void *ctx);/* 任意 */
} ml_rx_driver_ops_t;
```

- 受信ドライバは、外から来たクロックでバイトを組み立ててリングへ入れる。
  SPI スレーブなら SCK のサンプルエッジ、DVP なら PCLK のサンプルエッジ。
- `read()`: 溜まっているバイトを最大 `max` 個取り出す。
- `free_space()`: あと何バイト受け入れられるか。フロー線の `RX_READY` に使う。
- `capacity()`: リングの有効容量（1 スロット空き判定に使う実装ならバッファ長 - 1）。
- リングは単一生産者（ISR）/ 単一消費者（`read()`）で設計する。
  `ml_ring_t` は ISR から `ml_ring_put()`、メインから `ml_ring_read()` を呼べる。

### フロー制御

```c
typedef struct {
    void (*set_rx_ready)(void *ctx, bool ready);
    bool (*get_tx_ready)(void *ctx);
} ml_flow_ops_t;
```

`ml_link_config_t.flow_ops` に渡し、`flow_ctx` にポートのコンテキストを入れる。
`set_rx_ready` は自分の受信準備出力、`get_tx_ready` は相手の受信準備入力。

## 2. ソフトウェアポート

`include/mculink/ml_port_soft.h` と `src/ports/soft/ml_port_soft.c`。

GPIO を読み書きする関数を 2〜4 個用意するだけで、RP2040/RP2350・CH32V・AG32・AT32/STM32・ESP32 を
問わず、全幅（X1/X2/X4/X8/X16）と DVP8 を同じ API で使える。実際の速度は GPIO を
C で 1 クロックずつトグルする速度に律速されるので、次のような用途向け。

- 試作でのプロトコル確認
- ハードウェア SPI が 1 本しか空いていない MCU の片方向
- FPGA ファブリックや GPIO でしか並列バスを出せない MCU（AG32 など）
- DVP の 8bit パラレルで受ける側の試作

フック:

| フック | 役割 |
|---|---|
| `write_lanes(hw, value, lanes)` | lanes 本のデータ線へ値を出す（lane k = bit k） |
| `write_clock(hw, level)` | SCK / PCLK の実レベルを出す |
| `write_href(hw, active)` | DVP の HREF（任意） |
| `pulse_vsync(hw)` | DVP の VSYNC（任意。送信バースト先頭で 1 回） |
| `read_lanes(hw, lanes)` | lanes 本のデータ線を読む |
| `is_valid(hw)` | false の間はクロックを取り込まない（DVP の HREF など） |

送信のクロックは `spi_mode` の CPOL からアイドルレベルを決め、
データを出してから「アクティブ → アイドル」の順にトグルする。
DVP8 は PCLK アイドル Low、立上りでデータを出す。
受信は `ml_soft_rx_clock_isr()` をサンプルエッジの割り込みから呼ぶ。
`is_valid` が付いていれば、HREF が無効なクロックは読み捨てる。

`ml_soft_rx_init()` に渡すリングは `ml_ring_t` の仕様どおりバッファ長 - 1 が有効容量になる。
リングが満杯のときに届いたバイトは `dropped_bytes` に数えて捨てる。

フロー線は `ml_soft_flow_ops()` が返す `ml_flow_ops_t` を `flow_ops` に入れ、
`flow_ctx` に `ml_soft_flow_hooks_t *` を渡す。

## 3. 対象 MCU ごとの実装メモ

以下はポート実装を書くときの方針。ソフトウェアポートなら、どの MCU でも
「レーン出力・クロック出力・レーン入力・割り込み」の 4 つを書けば動く。

### RP2350 / RP2040

- ハードウェア SPI は X1 の送信マスター、または X1 の受信スレーブに使う。
  送信は `spi_write16_blocking` 相当を DMA にして、TX FIFO の空きで `write()` の受領数を決める。
  受信スレーブは RP2040 のハードウェア SPI スレーブが CS の扱いに癖があるので、
  PIO の連続サンプル（`in pins, 1` を SCK エッジで回し、autopush でバイト化、RX FIFO/DMA）が素直。
- X2/X4/X8/X16 と DVP は PIO + DMA で実装できる。
  TX は OSR から `lanes` 本を `out pins` し、side-set で SCK を出す。
  RX は `in pins, lanes` を PCLK/SCK で回し、シフタで 8bit に詰めて DMA リングへ。
  PIO の FIFO は浅いので、RX は DMA リングを深めに取り、フロー線で止める。
- RP2350 は PIO の命令数・GPIO 数に余裕がある。RP2040 も PIO 2 ブロックあるので、
  1 方向に 1 ブロック使えば 2 方向を同時に回せる。
- フロー線は GPIO 入力（TX_READY を読む）と GPIO 出力（RX_READY を書く）。
  必要なら GPIO 割り込みで `ml_soft_rx_clock_isr()` の代わりに PIO の RX FIFO を起こす。

### CH32V（CH32V203 / CH32V307 など）

- ハードウェア SPI は X1 の送信マスター、または X1 受信スレーブに使う。
  WCH の SPI は 8/16bit のデータフレームを選べるので、`word_bits = 16` はそのまま使える。
- 受信スレーブをハードウェア SPI で使うときは CS を付けるか、GPIO 割り込みで
  SCK エッジを拾ってソフトウェアでバイト化する（ch32fun / WCH SDK の EXTI）。
- Dual/Quad/Octo/X16 を並列 GPIO + DMA で出す場合は、GPIO ポートの書き込みと
  タイマー/DMA でクロックを作る。CH32V203 は PIO が無いので、
  高速な多線幅は GPIO ポート操作 + タイマー（または SPI の 16bit フレームで妥協）。
- フロー線は GPIO 出力/入力。`ml_soft_flow_ops()` 用の薄いフックを書く。

### AG32（AG32VF303CCT など）

- AG32 は MCU と 2K LUT4 のファブリックが AHB/APB でつながっている。
  Dual/Quad/Octo/X16 と DVP はファブリック側で作るのが本命。
  ファブリックに送受信のシフタと FIFO（M9K 4 個 = 4KB）を置き、MCU は AHB 経由で
  送信データを書き、受信リングを読む。
- ファブリックの FIFO やフロー線の制御は `ml_tx_driver_t` / `ml_rx_driver_t` の
  背後に隠す。MCU 側の `write()` は AHB の送信レジスタへ、`read()` は受信レジスタから。
- 既存の 2 SPI ペリフェラルは X1 の送信/受信に使える。X16 は 16 本のファブリック I/O が要るので、
  LQFP48 の 34 I/O とバックパックの他機能とのピン配分に注意（`docs` の会話メモ参照）。
- ソフトウェアポートはファブリック経由の GPIO フックでそのまま動く。

### AT32 / STM32 系

- STM32 の SPI（または AT32 の SPI）は X1 の送信マスター、受信スレーブに使う。
  8/16bit フレームに対応する。ハードウェア SPI スレーブは CS を付けるか、
  NSS をソフトウェアで管理する。
- QuadSPI / OctoSPI を持つ品種は X4/X8 のハードウェア候補。DCMI（STM32）や
  カメラインタフェース（AT32 の一部）は DVP8 の受信に使える。
- DVP8 の送信側は GPIO ポート + タイマー/DMA。受信は DCMI の連続モードか、
  GPIO 割り込み + ソフトウェアポート。
- フロー線は GPIO + EXTI（受信準備の変化を割り込みにするなら）。
  HAL/LL のどちらでも、`write()` / `read()` のコールバックを束ねる薄いポートを書く。

### ESP32 / ESP32-S3 など

- ESP-IDF の `spi_master`（送信専用）と `spi_slave`（受信専用）を 2 本の SPI に割り当てる。
  ESP32 の SPI は Dual/Quad モードを持つが、汎用の送信専用リンクとして使う場合は
  コマンド/アドレス付きのフラッシュ用プロトコルに引きずられないよう、
  `spi_master` の 1 線モードか、LCD/CAM 用の並列パラレル出力を使うのが安全。
- ESP32-S3 の LCD_CAM ペリフェラルは DVP のカメラ入力（8bit + PCLK/HREF/VSYNC）を持ち、
  DVP8 の受信にそのまま使える。DVP の送信は LCD の並列 8bit 出力 + PCLK で作れる。
- フロー線は GPIO。ESP-IDF の `gpio_get_level` / `gpio_set_level` をフックにする。
- ESP32 は SPI が 2〜4 本あるが、`spi_slave` と `spi_master` を同時に使うときは
  DMA チャネルと割り込みの優先度に注意する。

## 4. DVP を受信専用スレーブの代わりに使うとき

DVP はもともとカメラ入力の 8bit パラレルで、PCLK に合わせて D[7:0] をサンプルする。
SPI の 8bit 受信専用スレーブと同じく、クロックは相手（送信側）が出すので、
受信側は PCLK のサンプルエッジでバイトをリングへ入れるだけでよい。

- 受信側: PCLK を GPIO 割り込み（または DCMI / LCD_CAM / PIO）で拾い、
  `ml_soft_rx_clock_isr()` 相当で D[7:0] を読む。
- HREF がある場合は `is_valid` に入れて、無効期間の PCLK を無視する。
- VSYNC がある場合は、その割り込みで `ml_soft_rx_reset()` を呼び、フレーム先頭で
  ビットの積み残しを捨てる。
- 送信側は 8 本のデータ線と PCLK を出し、HREF をバースト中だけ High、VSYNC を先頭で 1 回パルスする。
  ソフトウェアポートの `ml_soft_tx_t` がこの順序を出す。

DVP の受信側は SPI スレーブと違って CS やビット数カウントが不要で、8bit 固定なので、
X8 SPI の代わりとして配線もコードも単純になる。フロー線は SPI のときと同じ 2 本を使える。
