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

`include/mculink/ml_port_rp2.h`、`src/ports/rp2/`。CMake で
`-DMCULINK_RP2_PORT=ON` にすると `mculink_rp2` ターゲットができ、Pico SDK の
`hardware_pio` / `hardware_spi` / `hardware_dma` にリンクする。PIO とネイティブの
どちらも「TX 専用マスター」「RX 専用スレーブ」の 2 系統を用意している。

| API | 方式 | 幅 | 備考 |
|---|---|---|---|
| `ml_rp2_pio_tx_*` | PIO + DMA | X1/X2/X4/X8/X16、DVP8 | 1 シンボル 3 PIO サイクル。`clock_hz` ≤ `clk_sys/3`。`reverse_lanes` 可 |
| `ml_rp2_pio_rx_*` | PIO + DMA リング | X1/X2/X4/X8/X16、DVP8 | 外部 SCK をサンプリング。`clkdiv` 既定 1.0。`reverse_lanes` 可 |
| `ml_rp2_native_tx_*` | ハードウェア SPI + DMA | X1（`word_bits` 8/16） | 任意で CS を Low 固定 |
| `ml_rp2_native_rx_*` | ハードウェア SPI スレーブ + DMA リング | X1（`word_bits` 8/16） | CS ピン必須（外で Low 固定でも可） |

- **幅の選び方**: PIO の `ml_rp2_pio_tx_cfg_t` / `ml_rp2_pio_rx_cfg_t` の `phy.iface` で
  `ML_IF_SPI_X1`〜`ML_IF_SPI_X16` または `ML_IF_DVP8` を選ぶ。PIO TX は 1 プログラム
  3 命令、RX は 3 命令（CPHA=1 は開始時の休止待ちを入れた 4 命令）で、1 シンボルごとに
  データを出し、SCK をアクティブ→アイドルとトグルする。SPI モード 0〜3 は
  `phy.spi_mode` の CPOL/CPHA で切り替える。`reverse_lanes = true` にするとデータ線の
  並びを逆にする（lane 0 が最も高いピン。GP14.. と GP33.. を逆順に配線したときなど）。
- **TX 初期化**: 最初に休止レベルを出力値へ入れ、そのあとで出力許可を立てる。開始時の
  一瞬の 0 をモード 3（休止 High）の受信側が余分なクロック縁として拾わないようにするため。
  `ml_rp2_pio_tx_deinit()` は出力許可を下ろしてピンを解放する。
- **RX 初期化**: データ線と SCK を入力にするため、PIO の出力許可を明示的に下ろす
  （同じ PIO の送信で残った設定を持ち越さない）。CPHA=1 は最初に休止レベルを待ってから
  アクティブ→休止の縁でサンプルする。
- **PIO TX**: バイトを 32bit のシンボル列（X16 なら 16bit×2）へ詰め、64 ワードのステージから
  DMA で PIO の TX FIFO へ流す。PIO は 1 ワード 32bit を必ず送り切るので、フレーム末の
  32bit に満たない部分は `flush()` が 0 で詰める。受信側の PIO は 8bit（X16 は 16bit）ごとに
  autopush し、DMA が 128 ワード（512 バイト境界合わせ）のリングへ書く。
- **PIO RX**: 外部 SCK を PIO で待ち、サンプルエッジで `in pins, lanes` する。
  PIO クロックは `clkdiv` で調整でき、外部 SCK より十分速くすること（目安は SCK 周期 ≥
  4 PIO サイクル）。受信ワードは `poll()` でバイト列に直してユーザーのリングへ移す。
  DVP8 は 8 本パラレル + PCLK として同じ PIO で受ける（HREF/VSYNC のゲートは PIO RX には無い。
  必要ならソフトウェアポートを使う）。
- **ネイティブ TX**: ハードウェア SPI をマスター送信専用で使い、256 バイトのステージから
  DMA で SPI の TX FIFO へ流す。MISO 側の RX FIFO は `poll()` で読み捨てる。
  `cs_pin` を指定すると初期化時に Low に固定する。
- **ネイティブ RX**: ハードウェア SPI をスレーブ受信専用で使い、RX FIFO から DMA で
  256 バイト境界のリングへ流す。`word_bits = 16` は 16bit フレームをそのまま受け、
  上位バイト→下位バイトの順で 2 バイトに分ける。CS ピンは必須（SPI の CSn に入る
  ピンを渡す）。RP2350B2 実機では CPHA=1/3 は CSn を Low 固定のまま連続受信できたが、
  CPHA=0/2 は語ごとに CSn を High に戻す必要があった（Low 固定では最初の 1 語だけ
  受信し、2 語目以降が来ない）。ネイティブ TX の `cs_pin` は初期化時に Low 固定に
  するだけなので、ネイティブ RX と CPHA=0/2 でつなぐ場合は CS を外から語ごとに
  トグルするか、CPHA=1/3 を使うこと。
- **PIO とネイティブの混在**: どちらも同じバイトストリームなので、
  送信をネイティブ X1・受信を PIO X1 のように混ぜてもよい。X2 以上は PIO を使う。
  両方向で別々の SPI インスタンス（例: TX に spi0、RX に spi1）を用意すること。
- **制約**: PIO のピンは 0..`NUM_BANK0_GPIOS-1`（RP2040/RP2350A は 0..29、RP2350B は
  0..47）から選ぶ。RP2350B の PIO は 1 インスタンスにつき 0..31 または 16..47 の窓だけを
  使えるので、選んだピンに収まる GPIO base を初期化時に設定する。同じ PIO で両方の窓の
  ピンを混ぜることはできない（別の PIO を使う）。ほかのプログラムが載っていて base を
  切り替えられないときは `ML_ERR_INVALID` を返す。ボードで PSRAM CS や UART に使っている
  ピンは避けること（WeAct Studio RP2350B Core では GP47 が PSRAM CS）。コンテキストは
  static / グローバルに置く（PIO RX とネイティブ RX は DMA リング用に
  512 / 256 バイト境界へ合わせた配列を持つ）。PIO RX のリングは
  `ML_RP2_PIO_RX_RING_WORDS`、ネイティブ RX は `ML_RP2_NATIVE_RX_BUF_BYTES` で
  2 のべき乗の範囲で変更できる。PIO 受信の DMA はリングへ上書きするので、
  フロー制御線（RX_READY/TX_READY）を必ず使うか、ポーリング間隔を短くすること。
- **実機確認**: 2026-12-17、RP2350B2（WeAct Studio RP2350B Core）で GP14..23 ↔ GP33..24 の
  10 本逆順ループバックを使い、PIO の X1/X2/X4/X8 × SPI モード 0〜3（両方向）、
  `reverse_lanes`、DVP8 ループバック、全二重 X4 リンク（モード 0〜3）を確認した。
  ネイティブ SPI は TX（SPI0/SPI1、8/16bit、モード 0〜3）→ PIO RX と、PIO TX →
  ネイティブ RX（同じく 8/16bit、モード 0〜3）を確認した。ネイティブ RX 側は CPHA=1/3 は
  CS 固定 Low、CPHA=0/2 は語ごとの CS トグルで確認している。ネイティブ同士の直結は
  この逆順配線では SCK ピンが合わず未確認。
  ピン単体は PIO TX と RX を同じピンに割り当てる内部ループバックで、GP47 を除く
  GP0〜46 を確認した（GP16 は外部配線 16-31 とぶつからないよう sck を 32 に変更）。
  高位ピンの X2/X4/X8（36〜43 番など）も内部ループバックでモード 0〜3 を確認した。
  GP47 はボードの PSRAM CS に使われているため未確認。GP44/45 は UART と共用なので、
  テスト中だけ PIO に切り替えて確認した。RP2040 向けはビルド・リンクのみ確認
  （実機は未確認）。
- **フロー制御**: コアの `ml_flow_ops_t` に GPIO の `set_rx_ready` / `get_tx_ready` を渡す。
  受信ドライバの `free_space()` は、ユーザーリングだけでなく DMA ワードリングと
  未変換ワードも含めて空きを返す。

### CH32V（CH32V203 / CH32V307 など）

`include/mculink/ml_port_ch32v.h`。実体は `ml_port_spi_reg.h` / `src/ports/spi_reg/` の
共通レジスタ SPI(X1) ポートで、WCH のヘッダには依存しない。

- 対応: CH32V20x/30x の SPI（CTLR1/CTLR2/STATR/DATAR、CPHA/CPOL/MSTR/BR/SPE/DFF/SSM/SSI の並び）。
- `spi_base` に `(void *)(uintptr_t)SPI1_BASE` など、`pclk_hz` に APB クロックを渡す。
  ペリフェラルクロックの有効化と SCK/MOSI（RX は RX ピン）の AF 設定はボード側で行う。
- TX はマスター送信専用（ソフトウェア NSS=High）。送信ステージのリングへ `write()` が積み、
  `poll()` が TXE を見て DATAR へ出し、RXNE を読み捨てる。RX はスレーブ受信専用
  （ソフトウェア NSS=Low 固定）で、`poll()` が RXNE を読んでリングへ入れる。
- 8bit / 16bit フレーム（DFF）に対応。16bit の TX 端数 1 バイトは `flush()` で下位 0 詰め。
- 割り込みや DMA はまだ使わず、`ml_link_poll()` のたびにハードウェアの浅いバッファを
  出し入れする。高レートでは DMA 版を追加する余地がある。
- ホストでの構文チェック・レジスタモック試験は実施済み（実機は未確認）。

### AG32（AG32VF303CCT など）

AG32 のファブリックに X1〜X16 の送受信 PHY を実装した RTL と、そのレジスタを叩く C ポートがある。
詳細とレジスタ表・資源見積もりは [`rtl/ag32/README.md`](../rtl/ag32/README.md) を見ること。

- RTL: `rtl/ag32/ml_ag32_fifo.sv`、`ml_ag32_packer.sv`、`ml_spi_tx_core.sv`、
  `ml_spi_rx_core.sv`、`ml_ag32_tx_phy.sv`、`ml_ag32_rx_phy.sv`
- C ポート: `include/mculink/ml_port_ag32.h`、`src/ports/ag32/ml_port_ag32.c`
- パラメータ `WIDTH` は 1/2/4/8/16。TX PHY と RX PHY は別モジュールで、
  それぞれに 16 ワードのレジスタバス（CTRL/CLKDIV/TXDATA/STATUS/LEVEL/CMD、
  RX は RXTHRESH/RXDATA）を持つ。
- MCU からファブリックのレジスタを読む/書くには `ml_ag32_bus_t` の
  `read32` / `write32` コールバックを渡す。AGM の AHB/APB ブリッジや自作の
  レジスタインタフェースに合わせて、32bit ワードアクセスの 2 関数を書くだけ。
- TX PHY は FIFO と packer と送信コアを持ち、`TXDATA` にバイトを書くと
  FIFO に積まれ、packer が WIDTH ビットのシンボルへ詰めて SCK を出す。
  X16 の端数バイトは CMD の flush ビットで 0 詰めする。
- RX PHY は外部 SCK を `clk` で 2 段同期してエッジを拾い、WIDTH 本のデータを
  シンボルとして取り込んでバイトに直し、FIFO へ積む。FIFO レベルが
  RXTHRESH 以下のとき `rx_ready_o` を High にする。TX PHY は `flow_enable` が
  有効で `tx_ready_i` が Low の間、次のシンボルを始めない。
- フロー制御線はファブリックの `rx_ready_o` / `tx_ready_i` を直結して使うので、
  AG32 側のリンクでは `flow_ops` を省略してよい（相手側 MCU の GPIO フロー線と
  そのままつなぐ）。
- レーン配置はソフトウェアポートと同じ（MSB 先、lane k = bit k、
  X16 は 1 バイト目が lane15..8）。SPI モードは 0〜3 をサポートする。

### AT32 / STM32 系

`include/mculink/ml_port_stm32.h` と `include/mculink/ml_port_at32.h`。
どちらも `ml_port_spi_reg.h` の共通実装（SPI v1/v2 のレジスタ配置）を包んだもの。

- 対応: STM32F0/F1/F3/F4/L4/G4 など、AT32F4 系などで、CR1/CR2/SR/DR と
  CPHA/CPOL/MSTR/BR/SPE/DFF/SSM/SSI、SR の RXNE/TXE/BSY が共通の SPI。
  STM32H7 の新しい SPI や、QuadSPI/OctoSPI、AT32 の QSPI、DCMI/LCD パラレルは対象外。
- `spi_base` に `(void *)(uintptr_t)SPI1_BASE` など、`pclk_hz` に APB クロックを渡す。
  RCC/CRM のクロック有効化と GPIO の AF 設定はボード側で行う。
- TX はソフトウェア NSS=High のマスター送信専用、RX はソフトウェア NSS=Low のスレーブ受信専用。
  8bit / 16bit フレーム、`poll()` による送受信、TX ステージ用リングと RX リング。
- 割り込み/DMA はまだ使っていない。高速化は次段で DMA を足す。
- ホストでの構文チェック・レジスタモック試験は実施済み（実機は未確認）。

### CVITEK（Milk-V Duo / Duo 256M / Duo S のスモールコア）

`include/mculink/ml_port_cvitek.h` / `src/ports/cvitek/ml_port_cvitek.c`。
CV1800B / SG2002 / SG2000 のスモールコア（C906 @700MHz）をベアメタル／
FreeRTOS なしで使う前提のポート。

- **TX（`ml_cvitek_spi_tx_*`）**: 内蔵 SPI マスター（DesignWare APB SSI 互換）を
  送信専用で使う。X1、8bit / 16bit フレーム、SPI モード 0..3。
  `spi_base` は SPI2 = `ML_CVITEK_SPI2_BASE`（Duo / Duo 256M のヘッダ側）または
  SPI3 = `ML_CVITEK_SPI3_BASE`（Duo S の J3）。`ref_clk_hz` は 187.5MHz か 100MHz。
  `CTRLR0` を TMOD=送受信・FRF=Motorola SPI にして RX FIFO は `poll()` で読み捨てる。
  FIFO は 8 段なので、送信ステージ用小リングを経由して TXE のたびに DR へ書く。
  16bit フレームの端数 1 バイトは `flush()` で下位 0 詰め。
- **RX（`ml_cvitek_octal_rx_*`）**: CVITEK の SPI はマスター専用なので、RX は
  **GPIO ポート 1 本を 8bit パラレル（Octal 風）でポーリングするソフトスレーブ**。
  `gpio_port_base` に GPIOB（`ML_CVITEK_GPIOB_BASE`）など、`data_masks[8]` に
  lane 0..7 のビットマスク、`sck_mask` にクロックのビットを渡す。
  `poll()` は `EXT_PORTA`（+0x50）を 1 回読み、SCK の有効エッジなら
  8 データ線をまとめて 1 バイトに直してリングへ入れる。
  SCK と 8 データ線を同じ GPIO ポートに集めると 1 回の MMIO 読みで済む。
  ピンの GPIO 機能切替と pinmux はボード初期化で先に行う。DDR は init で入力に落とす。
- **Duo S の J3（3.3V）の配線例**:
  - Duo→sgnano: SPI3 の B15（SCK, 23ピン）＋ B13（SDO, 19ピン）
  - sgnano→Duo: 残りの GPIOB 9 本（B11, B12, B14, B16, B18, B19, B20, B21, B22）を
    8 データ + SCK の Octal RX に。`data_masks` で lane へ割り当てる
  - フロー制御: J3 の空き A ポート GPIO 2 本（例 A18/A19）
  - **J4 は 1.8V なので使わない**。J3 の 3.3V 側だけで組む
- **sgnano 側との組み合わせ**: sgnano の PIO2 で TX の Octal X8（RP2350 の
  `ml_rp2_pio_tx_*`）と RX の X1（`ml_rp2_pio_rx_*`）を使う。C ボードは空きが
  GP34〜41 の 8 本しかないため Octal TX（8 データ + SCK）に足りない。F ボードか、
  C ボードでは Quad X4 に落とす／MIDI・ADC のピンを譲る必要がある。
- **速度の目安**: 10Mbit/s（= 1.25MB/s）なら Octal RX の SCK は約 1.25MHz。
  C906 @700MHz のポーリングで余裕。10MB/s（SCK 約 10MHz）は専用ループと
  Linux 側への処理分離が要る。
- Linux（大コア）との共有は、スモールコアに割り当てた DDR 領域（既定 768KB 程度）に
  リングを置き、メールボックスはドアベルに使う。この共有メモリ層はまだライブラリに
  含めていない（アプリ側で用意）。
- ホストでのビルド確認とレジスタモック試験は実施済み（実機は未確認）。

### Luckfox Pico / Luckfox Lyra（Linux spidev）

`include/mculink/ml_port_luckfox.h` / `src/ports/luckfox/ml_port_luckfox.c`。
Linux の spidev を使うポートで、Luckfox Pico（RV1103 / RV1106）と
Luckfox Lyra（RK3506G2）の両方で使う想定。CMake で `-DMCULINK_LUCKFOX_PORT=ON`
にすると `mculink_luckfox` ターゲットができる（pthread が必要）。

- **TX（`ml_luckfox_tx_*`）**: マスター側の `/dev/spidevX.Y` を O_RDWR で開き、
  mode / 8bit / 速度を ioctl で設定。`write()` は `SPI_IOC_MESSAGE(1)` で
  転送完了まで待つ（最大 4KB ずつ、残りはコアが再呼び出し）。X1・8bit のみ。
- **RX（`ml_luckfox_rx_*`）**: スレーブ側の `/dev/spidevX.Y` をバックグラウンドの
  pthread が繰り返し `SPI_IOC_MESSAGE(1)` で受信し、リングへ積む。
  リングは SPSC の `ml_ring_t`。chunk 長は既定 2048 バイト
  （`ML_LUCKFOX_RX_CHUNK_BYTES` または設定で変更）。
- **必要なカーネル・デバイスツリー**: Luckfox の SDK で
  `CONFIG_SPI_SLAVE`、Rockchip SPI slave 対応（`spi-rockchip-slave`／ベンダパッチ）、
  スレーブ側の device tree に `spi-slave;` と `rockchip,spidev` の子ノードが必要。
  マスター用とスレーブ用で別の SPI コントローラ（例: マスター spi0、スレーブ spi1）を
  使う。スレーブは CS の区切りでトランザクションが切れるので、マスター側は送信ごとに
  CS を切り替えること。
- **対象チップの SPI**: RV1103/RV1106 は SPI0/SPI1 の 2 本、RK3506 は SPI0/1
  （master/slave 両対応）と SPI2（slave 専用）の 3 本。どちらも Linux の
  Cortex-A7 側から spidev で見る。Lyra の Cortex-M0 側でベアメタルに動かす
  専用ポートはまだ無い（CPU 負荷を下げたいときの将来案）。
- フロー制御線はこのポートに含めない（必要なら `ml_flow_ops_t` を別途用意）。
- ホスト Linux のヘッダでコンパイル確認済み。実機での確認はまだ。

### ESP32 / ESP32-S3

`include/mculink/ml_port_esp32.h` / `src/ports/esp32/ml_port_esp32.c`。
ESP-IDF の `spi_master`（TX 専用マスター）と `spi_slave`（RX 専用スレーブ）を使う。

- 対応: X1 の 8bit バイトストリームのみ。TX は送信ステージのリングから 256 バイトずつ
  非同期トランザクション（`spi_device_queue_trans`）で出し、`poll()` で完了を回収する。
- RX は `spi_slave` のトランザクションで受け、完了ごとに 256 バイトのバッファから
  ユーザーリングへ写して次のトランザクションを張り直す。
- **CS が必要**（ESP-IDF の SPI スレーブは CS のエッジでトランザクションを区切る）。
  CS を付けない連続ストリームで使う場合は、GPIO フックのソフトウェアポートを使うこと。
- ESP32-S3 は LCD_CAM の DVP カメラ入力があるが、このポートではまだ使っていない。
  DVP はソフトウェアポートで受けるか、今後の専用ポートで対応する。
- ESP-IDF の実機ビルドはまだ（この環境に ESP-IDF がない）。コンポーネントの
  `REQUIRES` に `esp_driver_spi` / `esp_driver_gpio`（古い IDF は `driver`）を入れる。
- ESP32-WROVER（ESP32 無印）と ESP32-S3 開発ボードのどちらも同じ C API で使える。
  S3 の SPI は本数・DMA チャネルに余裕があるので、TX/RX で別ホストを使う。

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
