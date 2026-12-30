#ifndef LOG_TRANSFER_H_
#define LOG_TRANSFER_H_
//====================================//
// インクルード
//====================================//
#include <stdbool.h>
#include <stdint.h>

// 停止中にPCと共有する容量[B]。v5は下半分を公開し、上半分で次を読む。
#define LOG_TRANSFER_BLOCK_BYTES 16384U
// 調整パラメータ: 送信前にSWDプローブの応答を待つ上限[ms]。待機中のプローブは100ms間隔で確認する。
#define LOG_TRANSFER_PROBE_TIMEOUT_MS 500U
// 調整パラメータ: 各ブロックのPC受信確認を待つ上限[ms]。
#define LOG_TRANSFER_ACK_TIMEOUT_MS 10000U

enum { LOG_TRANSFER_IDLE, LOG_TRANSFER_START, LOG_TRANSFER_DATA, LOG_TRANSFER_DONE, LOG_TRANSFER_ERROR };
enum { LOG_TRANSFER_OK, LOG_TRANSFER_OPEN, LOG_TRANSFER_HEADER, LOG_TRANSFER_READ,
    LOG_TRANSFER_CLOSE, LOG_TRANSFER_TIMEOUT, LOG_TRANSFER_DISCONNECTED, LOG_TRANSFER_LOCK,
    LOG_TRANSFER_BUSY };

// 機体の画面用。PCと共有する転送状態には含めない。
typedef enum {
    LOG_TRANSFER_SENDING,
    LOG_TRANSFER_SENT,
    LOG_TRANSFER_NO_RECEIVER,
    LOG_TRANSFER_FAILED,
    LOG_TRANSFER_SKIPPED
} LogTransferState;

// PCが書くのはhostSessionとhostAckのみ。frameはFWが最後に公開する。
typedef struct {
    uint32_t magic[4], version, mailboxBytes, capacity;
    uint32_t hostSession, hostAck;
    uint32_t session, frame, status, number, fileBytes, offset, length, chunkCrc, fileCrc, error;
    uint8_t data[LOG_TRANSFER_BLOCK_BYTES];
} LogTransferMailbox;

//====================================//
// グローバル変数の宣言、定義
//====================================//
extern volatile LogTransferMailbox logTransferMailbox;

//====================================//
// プロトタイプ宣言
//====================================//
void logTransferInit(void);
void logTransferSetStatusCallback(void (*callback)(LogTransferState));
void logTransferSetSuppressed(bool suppressed);
void logTransferSendSaved(uint16_t number);
#endif
