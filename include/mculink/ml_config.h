#ifndef MCULINK_ML_CONFIG_H
#define MCULINK_ML_CONFIG_H

/* プロトコル版。フレーム先頭の上位 4bit と HELLO ペイロードに入る。 */
#define ML_PROTOCOL_VERSION 1u

/* ペイロード長の絶対上限（uint16_t の長さフィールドより小さい）。
 * 実際の長さは link 初期化時に渡すバッファからも制限される。 */
#ifndef ML_MAX_PAYLOAD
#define ML_MAX_PAYLOAD 4096u
#endif

/* フレームのヘッダ長と CRC 長。ワイヤ上はこのほかに 0x7E の旗が前後につく。 */
#define ML_HEADER_SIZE 6u
#define ML_CRC_SIZE 4u
#define ML_FRAME_OVERHEAD (ML_HEADER_SIZE + ML_CRC_SIZE)

/* 送信リングのうち制御フレーム用に空けておくバイト数。
 * HELLO / HELLO_ACK / PING / PONG をそれぞれ逃がせるだけの余裕を見ている。 */
#ifndef ML_TX_CTRL_RESERVE
#define ML_TX_CTRL_RESERVE 128u
#endif

/* ml_link_poll() が 1 回で受信ドライバから読む最大バイト数と作業用の長さ。 */
#ifndef ML_RX_POLL_CHUNK
#define ML_RX_POLL_CHUNK 32u
#endif
#ifndef ML_RX_POLL_BUDGET
#define ML_RX_POLL_BUDGET 256u
#endif

/* 送信ドライバへ一度に渡す最大バイト数（poll が長く居座らないため）。 */
#ifndef ML_TX_POLL_BUDGET
#define ML_TX_POLL_BUDGET 512u
#endif

/* ワイヤ上の特殊バイト（SLIP 風のエスケープ）。 */
#define ML_WIRE_FLAG 0x7Eu
#define ML_WIRE_ESC 0x7Du
#define ML_WIRE_ESC_FLAG 0x5Eu
#define ML_WIRE_ESC_ESC 0x5Du

/* HELLO / HELLO_ACK のペイロード長。 */
#define ML_HELLO_PAYLOAD_SIZE 8u
#define ML_HELLO_MAGIC0 'M'
#define ML_HELLO_MAGIC1 'L'

/* features ビット。 */
#define ML_FEAT_HW_FLOW (1u << 0)

#endif /* MCULINK_ML_CONFIG_H */
