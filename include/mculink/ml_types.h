#ifndef MCULINK_ML_TYPES_H
#define MCULINK_ML_TYPES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    ML_OK = 0,
    ML_ERR_INVALID,
    ML_ERR_NOMEM,
    ML_ERR_NO_SPACE,
    ML_ERR_TOO_LONG,
    ML_ERR_BUSY,
    ML_ERR_TIMEOUT,
    ML_ERR_STATE,
    ML_ERR_OVERFLOW,
    ML_ERR_CRC,
    ML_ERR_PROTOCOL,
    ML_ERR_UNSUPPORTED,
    ML_ERR_IO
} ml_status_t;

typedef enum {
    ML_LINK_STOPPED = 0,
    ML_LINK_HANDSHAKE,
    ML_LINK_UP
} ml_link_state_t;

typedef enum {
    ML_FRAME_HELLO = 1,
    ML_FRAME_HELLO_ACK = 2,
    ML_FRAME_DATA = 3,
    ML_FRAME_PING = 4,
    ML_FRAME_PONG = 5
} ml_frame_type_t;

/* 物理インタフェース。
 * SPI の数字は 1 クロックに並べて出すデータ線の本数。
 * ML_IF_SPI_X16 は 16 本並列の SPI 風インタフェースで、1 クロックに 16bit。
 * ML_IF_DVP8 は DVP 風の 8bit パラレル（D[7:0] + PCLK）。 */
typedef enum {
    ML_IF_SPI_X1 = 1,
    ML_IF_SPI_X2 = 2,
    ML_IF_SPI_X4 = 4,
    ML_IF_SPI_X8 = 8,
    ML_IF_SPI_X16 = 16,
    ML_IF_DVP8 = 0x108
} ml_iface_t;

#define ML_CAP_SPI_X1 (1u << 0)
#define ML_CAP_SPI_X2 (1u << 1)
#define ML_CAP_SPI_X4 (1u << 2)
#define ML_CAP_SPI_X8 (1u << 3)
#define ML_CAP_SPI_X16 (1u << 4)
#define ML_CAP_DVP8 (1u << 5)
#define ML_CAP_SPI_WORD16 (1u << 6)
#define ML_CAP_ALL                                                             \
    (ML_CAP_SPI_X1 | ML_CAP_SPI_X2 | ML_CAP_SPI_X4 | ML_CAP_SPI_X8 |           \
     ML_CAP_SPI_X16 | ML_CAP_DVP8 | ML_CAP_SPI_WORD16)

/* DVP の補助信号を使うかどうか（ポート実装のヒント）。 */
#define ML_PHY_F_HREF (1u << 0)
#define ML_PHY_F_VSYNC (1u << 1)

typedef struct {
    ml_iface_t iface;
    uint16_t word_bits; /* SPI のハードウェア語長: 8 または 16。DVP は 8。 */
    uint32_t clock_hz;  /* 目標クロック。ソフトポートは目安にだけ使う。 */
    uint8_t spi_mode;   /* SPI モード 0..3（CPOL は bit1、CPHA は bit0）。 */
    uint8_t dvp_flags;  /* ML_PHY_F_HREF / ML_PHY_F_VSYNC のヒント。 */
} ml_phy_config_t;

typedef struct {
    uint8_t version;
    uint8_t type;
    uint8_t flags;
    uint8_t seq;
    uint8_t ack;
    uint16_t len;
} ml_frame_hdr_t;

typedef struct {
    uint8_t flags;
    uint8_t seq;
    uint8_t ack;
    uint32_t rx_time_ms;
} ml_rx_meta_t;

typedef struct {
    uint32_t tx_bytes;        /* 送信ドライバへ渡したバイト数 */
    uint32_t rx_bytes;        /* 受信ドライバから読んだバイト数 */
    uint32_t tx_frames;       /* 送信リングへ積んだフレーム数 */
    uint32_t rx_frames;       /* CRC まで通ったフレーム数 */
    uint32_t tx_data_frames;
    uint32_t rx_data_frames;
    uint32_t tx_ctrl_frames;
    uint32_t rx_ctrl_frames;
    uint32_t rx_crc_errors;
    uint32_t rx_format_errors;
    uint32_t rx_protocol_errors;
    uint32_t rx_overflow_errors;
    uint32_t rx_seq_gaps;
    uint32_t rx_data_dropped;
    uint32_t flow_stalls;     /* 相手の RX 準備待ちで送信を止めた poll 回数 */
    uint32_t peer_timeouts;
} ml_link_stats_t;

typedef void (*ml_data_cb_t)(void *user, const uint8_t *payload, size_t len,
                             const ml_rx_meta_t *meta);
typedef void (*ml_state_cb_t)(void *user, ml_link_state_t state);

#ifdef __cplusplus
}
#endif

#endif /* MCULINK_ML_TYPES_H */
