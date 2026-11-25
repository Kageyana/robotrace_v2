#ifndef LOG_TRANSFER_H_
#define LOG_TRANSFER_H_
//====================================//
// インクルード
//====================================//
#include <stdint.h>

// 停止中にPCと共有する容量[B]。v5は下半分を公開し、上半分で次を読む。
#define LOG_TRANSFER_BLOCK_BYTES 16384U
// 調整パラメータ: 各ブロックのPC受信確認を待つ上限[ms]。
#define LOG_TRANSFER_ACK_TIMEOUT_MS 10000U

enum { LOG_TRANSFER_IDLE, LOG_TRANSFER_START, LOG_TRANSFER_DATA, LOG_TRANSFER_DONE, LOG_TRANSFER_ERROR };
enum { LOG_TRANSFER_OK, LOG_TRANSFER_OPEN, LOG_TRANSFER_HEADER, LOG_TRANSFER_READ,
    LOG_TRANSFER_CLOSE, LOG_TRANSFER_TIMEOUT, LOG_TRANSFER_DISCONNECTED, LOG_TRANSFER_LOCK,
    LOG_TRANSFER_BUSY };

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
void logTransferSendSaved(uint16_t number);
#endif
