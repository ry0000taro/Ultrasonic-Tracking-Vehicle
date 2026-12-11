package vehicle

import com.fazecast.jSerialComm.SerialPort
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.currentCoroutineContext
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.flow
import kotlinx.coroutines.flow.flowOn
import kotlinx.coroutines.isActive
import kotlinx.coroutines.withContext

/** PC のシリアルポート(ST-Link の仮想 COM など)から読む。共通部分の LineSource の PC 版。 */
class SerialLineSource private constructor(private val port: SerialPort) : LineSource {

    override val lines: Flow<String> = flow {
        val buf = ByteArray(256)
        val line = StringBuilder()
        while (currentCoroutineContext().isActive && port.isOpen) {
            val n = port.readBytes(buf, buf.size)         // 100ms でタイムアウトして 0 が返る(止めるときに抜けられる)
            if (n < 0) break                               // ポートが抜かれたなど
            for (i in 0 until n) {
                val c = (buf[i].toInt() and 0xFF).toChar()
                if (c == '\n') {
                    emit(line.toString().trimEnd('\r'))
                    line.clear()
                } else if (line.length < 512) {            // 改行が来ないゴミで膨らまないようにする
                    line.append(c)
                } else {
                    line.clear()
                }
            }
        }
    }.flowOn(Dispatchers.IO)

    override suspend fun send(text: String) {
        withContext(Dispatchers.IO) {
            val bytes = text.toByteArray(Charsets.US_ASCII)
            port.writeBytes(bytes, bytes.size)
        }
    }

    override fun close() {
        port.closePort()
    }

    companion object {
        /** 使えるポートの名前(例: COM3 - STMicroelectronics STLink Virtual COM Port) */
        fun availablePorts(): List<Pair<String, String>> =
            SerialPort.getCommPorts().map { it.systemPortName to it.descriptivePortName }

        /** ポートを 115200bps で開く。開けなければ失敗(Result)を返す(他のソフトが使っている、など)。 */
        fun open(systemPortName: String): Result<SerialLineSource> = runCatching {
            val port = SerialPort.getCommPort(systemPortName)
            port.setComPortParameters(115200, 8, SerialPort.ONE_STOP_BIT, SerialPort.NO_PARITY)
            port.setComPortTimeouts(SerialPort.TIMEOUT_READ_SEMI_BLOCKING, 100, 0)
            check(port.openPort()) { "$systemPortName を開けません(他のソフトが使っていませんか)" }
            SerialLineSource(port)
        }
    }
}
