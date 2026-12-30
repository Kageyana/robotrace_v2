//====================================//
// インクルード
//====================================//
#include "main.h"
#include "SDcard.h"
#include "logBinary.h"
#include "logTransfer.h"
#include "logTransferColumn.h"
#include "remoteRun.h"
#include "runMemory.h"
#include "ff.h"
#include <stddef.h>

//====================================//
// グローバル変数の宣言、定義
//====================================//
// 機体での実体はrunMemory.cのsharedRunRam。dataとlogTransferColumnModelは走行計画と同じ番地に重なる。
// 初期値は持てないため、先頭76BのヘッダはlogTransferInitで設定する。
#ifdef __arm__
extern LogTransferColumn logTransferColumnModel;
#else
volatile LogTransferMailbox logTransferMailbox;
static LogTransferColumn logTransferColumnModel;
#endif
static uint32_t frameCounter;
static void (*statusCallback)(LogTransferState);
static bool transferSuppressed; // trueの間はSD保存後の転送を行わない
_Static_assert(offsetof(LogTransferMailbox, hostSession) == 28U, "PC control offset");
_Static_assert(offsetof(LogTransferMailbox, data) == 76U, "PC payload offset");
_Static_assert(sizeof(LogTransferMailbox) == 76U + LOG_TRANSFER_BLOCK_BYTES, "PC mailbox layout");

//====================================//
// プロトタイプ宣言
//====================================//

/////////////////////////////////////////////////////////////////////
// モジュール名 logTransferInit
// 処理概要     PCが照合する識別子と領域の大きさを設定する。起動直後に1回だけ呼ぶ
// 引数         なし
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
void logTransferInit(void)
{
    logTransferMailbox.version = 5U;
    logTransferMailbox.mailboxBytes = sizeof(LogTransferMailbox);
    logTransferMailbox.capacity = LOG_TRANSFER_BLOCK_BYTES;
    logTransferMailbox.magic[1] = 0x58544453U;
    logTransferMailbox.magic[2] = 0x4c49414dU;
    logTransferMailbox.magic[3] = 0x31584f42U;
    __DMB();
    logTransferMailbox.magic[0] = 0x474f4c52U;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 logTransferSetStatusCallback
// 処理概要     停止後のログ転送状態を通知する関数を登録または解除する
// 引数         callback: 通知先の関数。NULLで解除
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
void logTransferSetStatusCallback(void (*callback)(LogTransferState))
{
    statusCallback = callback;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 logTransferSetSuppressed
// 処理概要     SD保存後のログ転送を行わない期間を設定する。コースアウト後の帰還で転送を待たないために使う
// 引数         suppressed: true: 転送しない、false: 通常どおり転送する
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
void logTransferSetSuppressed(bool suppressed)
{
    transferSuppressed = suppressed;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 transferPublish
// 処理概要     書込み途中を示す0を挟み、安定したブロックをPCへ公開する
// 引数         status:転送状態、offset:ファイル位置[B]、length:データ長[B]
// 戻り値       公開したフレーム番号
/////////////////////////////////////////////////////////////////////
static uint32_t transferPublish(uint32_t status, uint32_t offset, uint32_t length)
{
    logTransferMailbox.frame = 0U;
    __DMB();
    logTransferMailbox.status = status;
    logTransferMailbox.offset = offset;
    logTransferMailbox.length = length;
    __DMB();
    if (++frameCounter == 0U) ++frameCounter;
    logTransferMailbox.frame = frameCounter;
    return frameCounter;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 transferWaitAck
// 処理概要     同一セッションの応答を停止中だけ有限時間待つ
// 引数         session:PC識別子、frame:確認対象のフレーム番号、timeoutMs:待機上限[ms]
// 戻り値       転送エラー番号。0は受信確認済み
/////////////////////////////////////////////////////////////////////
static uint32_t transferWaitAck(uint32_t session, uint32_t frame, uint32_t timeoutMs)
{
    uint32_t begin = HAL_GetTick();
    for (;;) {
        __DMB();
        if (logTransferMailbox.hostAck == frame) return LOG_TRANSFER_OK;
        if (logTransferMailbox.hostSession != session) return LOG_TRANSFER_DISCONNECTED;
        if ((uint32_t)(HAL_GetTick() - begin) >= timeoutMs) return LOG_TRANSFER_TIMEOUT;
        HAL_Delay(1U);
    }
}

/////////////////////////////////////////////////////////////////////
// モジュール名 logTransferSendSaved
// 処理概要     SD確定後のbin全体をPCの確認付きで転送する。ISRから呼ばない
// 引数         number:closeとrenameが成功したSDログ番号
// 戻り値       なし。転送失敗でもSD保存結果と原本を変更しない
/////////////////////////////////////////////////////////////////////
void logTransferSendSaved(uint16_t number)
{
    uint32_t session = logTransferMailbox.hostSession;
    if (modeLOG) return;
    if (transferSuppressed) {
        if (statusCallback) statusCallback(LOG_TRANSFER_SKIPPED);
        return; // SD原本は残るので、PCへは後でSDから取り込む。
    }
    if (session == 0U) session = remoteRunAwaitReceiver(number); // 手放し運転だけ、PCの受信開始を待つ
    if (session == 0U) {
        if (statusCallback) statusCallback(LOG_TRANSFER_NO_RECEIVER);
        return; // PCが待機していない場合はSDへ触れない。
    }
    logTransferMailbox.frame = 0U;
    __DMB();
    logTransferMailbox.session = session;
    logTransferMailbox.fileBytes = 0U;
    // v5ではIDLE・ファイル長0のフレームにSWDプローブが直接応答する。
    uint32_t readyFrame = transferPublish(LOG_TRANSFER_IDLE, 0U, 0U);
    uint32_t readyError = transferWaitAck(session, readyFrame, LOG_TRANSFER_PROBE_TIMEOUT_MS);
    logTransferMailbox.frame = 0U;
    __DMB();
    if (readyError || logTransferMailbox.hostSession != session) {
        if (statusCallback) statusCallback(LOG_TRANSFER_SKIPPED);
        return;
    }
    if (statusCallback) statusCallback(LOG_TRANSFER_SENDING);
    logTransferMailbox.number = number;
    logTransferMailbox.chunkCrc = 0U;
    logTransferMailbox.fileCrc = 0U;
    logTransferMailbox.error = 0U;
    uint32_t error = LOG_TRANSFER_OK, crc = UINT32_MAX, offset = 0U;
    bool locked = sd_fatfs_lock(500U), opened = false;
    FIL file;
    if (!locked) { error = LOG_TRANSFER_LOCK; goto finish; }
    char name[20];
    logBinaryName(name, sizeof(name), number, "bin");
    if (f_open(&file, name, FA_READ) != FR_OK) { error = LOG_TRANSFER_OPEN; goto finish; }
    opened = true;
    uint8_t headerBytes[LOG_BINARY_HEADER_BYTES];
    UINT received = 0U;
    LogBinaryHeader header;
    if ((uint64_t)f_size(&file) > UINT32_MAX ||
        f_read(&file, headerBytes, sizeof(headerBytes), &received) != FR_OK || received != sizeof(headerBytes) ||
        !logBinaryDecodeHeader(headerBytes, f_size(&file), &header) || header.number != number ||
        f_lseek(&file, 0U) != FR_OK) { error = LOG_TRANSFER_HEADER; goto finish; }
    logTransferMailbox.fileBytes = (uint32_t)f_size(&file);
    size_t workspaceBytes = 0U;
    uint8_t *workspace = sd_log_transfer_workspace(&workspaceBytes);
    // これ以降は走行計画と重なる領域を書き換える。次走の計画はSDのログから作り直す。
    if (!runMemoryReleaseForTransfer() || !logColumnReset(&logTransferColumnModel, workspace, workspaceBytes, header.recordBytes)) {
        error = LOG_TRANSFER_BUSY; goto finish;
    }
    error = transferWaitAck(session, transferPublish(LOG_TRANSFER_START, 0U, 0U), LOG_TRANSFER_ACK_TIMEOUT_MS);
    if (error) goto finish;
    /* Only the lower 8 KiB is published. The upper half remains firmware-owned
     * and can read the next SD block while the DK consumes the current one. */
    uint8_t *raw = (uint8_t *)logTransferMailbox.data + LOG_TRANSFER_BLOCK_BYTES / 2U;
    uint32_t length = logTransferMailbox.fileBytes;
    if (length > LOG_TRANSFER_BLOCK_BYTES / 2U) length = LOG_TRANSFER_BLOCK_BYTES / 2U;
    if (f_read(&file, raw, (UINT)length, &received) != FR_OK || received != length) {
        error = LOG_TRANSFER_READ; goto finish;
    }
    crc = logBinaryCrcUpdate(crc, raw, length);
    logTransferMailbox.frame = 0U;
    __DMB();
    uint32_t coding = logColumnEncode(&logTransferColumnModel, raw, length, raw);
    if (!coding) { error = LOG_TRANSFER_BUSY; goto finish; }
    if ((coding >> 28) == 1U &&
        (f_lseek(&file, 0U) != FR_OK || f_read(&file, raw, (UINT)length, &received) != FR_OK || received != length)) {
        error = LOG_TRANSFER_READ; goto finish;
    }
    memcpy((uint8_t *)logTransferMailbox.data, raw, coding & 0xffffU);
    while (offset < logTransferMailbox.fileBytes) {
        // 確認までは公開した下半分を保持する。
        logTransferMailbox.frame = 0U;
        __DMB();
        /* v5: low 16 bits are wire bytes; high bits are stride and raw/range mode. */
        logTransferMailbox.chunkCrc = coding;
        uint32_t frame = transferPublish(LOG_TRANSFER_DATA, offset, length);
        uint32_t nextLength = logTransferMailbox.fileBytes - offset - length;
        if (nextLength > LOG_TRANSFER_BLOCK_BYTES / 2U) nextLength = LOG_TRANSFER_BLOCK_BYTES / 2U;
        bool readFailed = false;
        uint32_t nextCoding = 0U;
        if (nextLength) {
            readFailed = f_read(&file, raw, (UINT)nextLength, &received) != FR_OK || received != nextLength;
            if (!readFailed) {
                crc = logBinaryCrcUpdate(crc, raw, nextLength);
                nextCoding = logColumnEncode(&logTransferColumnModel, raw, nextLength, raw);
                /* RAW fallback may have overwritten a consumed input prefix.
                 * Restore from the unchanged SD original; models advanced once. */
                if ((nextCoding >> 28) == 1U) {
                    readFailed = f_lseek(&file, offset + length) != FR_OK ||
                        f_read(&file, raw, (UINT)nextLength, &received) != FR_OK || received != nextLength;
                }
            }
        }
        error = transferWaitAck(session, frame, LOG_TRANSFER_ACK_TIMEOUT_MS);
        if (!error && readFailed) error = LOG_TRANSFER_READ;
        if (!error && nextLength && !nextCoding) error = LOG_TRANSFER_BUSY;
        if (error) goto finish;
        offset += length;
        length = nextLength;
        if (length) {
            logTransferMailbox.frame = 0U;
            __DMB();
            memcpy((uint8_t *)logTransferMailbox.data, raw, nextCoding & 0xffffU);
            coding = nextCoding;
        }
    }
    if (f_close(&file) != FR_OK) { opened = false; error = LOG_TRANSFER_CLOSE; goto finish; }
    opened = false;
    logTransferMailbox.fileCrc = ~crc;
    error = transferWaitAck(session, transferPublish(LOG_TRANSFER_DONE, offset, 0U), LOG_TRANSFER_ACK_TIMEOUT_MS);
finish:
    if (opened && f_close(&file) != FR_OK && !error) error = LOG_TRANSFER_CLOSE;
    if (locked) sd_fatfs_unlock();
    logTransferMailbox.error = error;
    if (error) {
        if (logTransferMailbox.hostSession == session) logTransferMailbox.hostSession = 0U;
        (void)transferPublish(LOG_TRANSFER_ERROR, offset, 0U);
    } else {
        logTransferMailbox.status = LOG_TRANSFER_IDLE;
    }
    if (statusCallback) statusCallback(error ? LOG_TRANSFER_FAILED : LOG_TRANSFER_SENT);
}
