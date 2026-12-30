//====================================//
// インクルード
//====================================//
#include "main.h"
#include "runMemory.h"
#include "pathFollower.h"
#include "logTransfer.h"
#include "logTransferColumn.h"
#include <stddef.h>

//====================================//
// グローバル変数の宣言、定義
//====================================//
#ifdef __arm__
// 走行計画と、停止後のログ転送だけが使う領域を同じ番地に重ねた実体。
// 先頭76Bの転送ヘッダはPCが走行中も読み書きするため、走行計画をその直後に置く。
// 転送はrunMemoryReleaseForTransfer()で計画を無効化してから使う。
static union
{
	struct
	{
		LogTransferMailbox mailbox;
		LogTransferColumn column;
	} transfer;
	struct
	{
		uint8_t transferHeader[offsetof(LogTransferMailbox, data)];
		RunMemory plan;
	} run;
} sharedRunRam __attribute__((used));

_Static_assert(offsetof(__typeof__(sharedRunRam), run.plan) == offsetof(LogTransferMailbox, data),
	"The run plan must not overlap the transfer mailbox header");
_Static_assert(sizeof(sharedRunRam.transfer) <= sizeof(sharedRunRam.run),
	"Transfer buffers must fit in the shared run RAM");
#else
RunMemory runMemory; // PC上の検証では重ねず、単独の変数にする。
#endif
RunMemoryOwner runMemoryOwner = RUN_MEMORY_NONE;

//====================================//
// プロトタイプ宣言
//====================================//

#ifdef __arm__
/////////////////////////////////////////////////////////////////////
// モジュール名 sharedRunRamSymbols
// 処理概要     sharedRunRamの各部に変数名と大きさを付ける。PC側はELFのこの名前と大きさを読む。
//              型の大きさをアセンブラへ渡すための関数で、呼び出さない（リンク時に除去される）
// 引数         なし
// 戻り値       なし
/////////////////////////////////////////////////////////////////////
#define SHARED_RUN_RAM_SYMBOL(name, type, offset) \
	__asm__ volatile(".global " #name "\n.type " #name ", %%object\n" \
		".set " #name ", sharedRunRam + %c0\n.size " #name ", %c1\n" \
		:: "i"(offset), "i"(sizeof(type)))
__attribute__((used)) static void sharedRunRamSymbols(void)
{
	SHARED_RUN_RAM_SYMBOL(logTransferMailbox, LogTransferMailbox, offsetof(__typeof__(sharedRunRam), transfer.mailbox));
	SHARED_RUN_RAM_SYMBOL(logTransferColumnModel, LogTransferColumn, offsetof(__typeof__(sharedRunRam), transfer.column));
	SHARED_RUN_RAM_SYMBOL(runMemory, RunMemory, offsetof(__typeof__(sharedRunRam), run.plan));
}
#endif

/////////////////////////////////////////////////////////////////////
// モジュール名 runMemoryPrepare
// 処理概要     停止中に共有RAMの使用先を選び、前の走行計画を無効化する
// 引数         owner: 新しく使用する走行方式
// 戻り値       true: 切替成功、false: 走行中または不正な方式
/////////////////////////////////////////////////////////////////////
bool runMemoryPrepare(RunMemoryOwner owner)
{
	if ((patternTrace > 10U && patternTrace < 100U) || modeLOG ||
		(owner != RUN_MEMORY_DISTANCE && owner != RUN_MEMORY_PATH)) return false;

	// 配列を書き換える前に、1ms割り込みからの計画参照を止める。
	optimalTrace = BOOST_NONE;
	numPPADarry = 0;
	numPPAMarry = 0;
	pathFollowerInvalidateRoute();
	runMemoryOwner = owner;
	return true;
}

/////////////////////////////////////////////////////////////////////
// モジュール名 runMemoryReleaseForTransfer
// 処理概要     停止後のログ転送へ共有RAMを渡すため、走行計画を無効化する。
//              終わった走行の方式は停止後の判定と表示に使うのでoptimalTraceは残す
// 引数         なし
// 戻り値       true: 転送で上書きしてよい、false: 走行中またはログ記録中
/////////////////////////////////////////////////////////////////////
bool runMemoryReleaseForTransfer(void)
{
	if ((patternTrace > 10U && patternTrace < 100U) || modeLOG) return false;

	// 配列を書き換える前に、割り込みと次走の経路キャッシュからの参照を止める。
	numPPADarry = 0;
	numPPAMarry = 0;
	pathFollowerInvalidateRoute();
	runMemoryOwner = RUN_MEMORY_NONE;
	return true;
}
