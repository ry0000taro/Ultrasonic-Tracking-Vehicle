package vehicle

import kotlinx.coroutines.flow.Flow

/**
 * 台車との通信の入口。共通部分は、これだけを知っている。
 * PC 版はシリアルポート、Android 版は Bluetooth（段階5）で実装する。
 */
interface LineSource {
    /** 受信した 1 行ずつ（改行は含まない）。通信が切れたら終わる。 */
    val lines: Flow<String>

    /** 台車へ送る（改行まで含めた 1 行）。 */
    suspend fun send(text: String)

    /** 通信を閉じる。 */
    fun close()
}
