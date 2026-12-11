package vehicle

/**
 * STM32 との通信の形式（Core/Inc/telemetry.h と同じ）。
 *
 * 台車 → 画面: `$ST,<状態>,<距離0..3>,<推定OK>,<θ[mrad]>,<速度左>,<速度右>*XX\n`
 * 画面 → 台車: `$CMD,STOP*XX\n`
 * XX は `$` と `*` の間の文字の XOR（16 進 2 桁、大文字）。
 */
object Telemetry {
    /** 本体（`$` と `*` の間）の XOR。 */
    fun checksum(body: String): Int = body.fold(0) { acc, c -> acc xor c.code } and 0xFF

    private fun hex2(v: Int): String = v.toString(16).uppercase().padStart(2, '0')

    private fun isHex(c: Char) = c in '0'..'9' || c in 'A'..'F' || c in 'a'..'f'

    /** 本体から、チェックサムと改行をつけた 1 行を作る。 */
    fun frame(body: String): String = "$" + body + "*" + hex2(checksum(body)) + "\n"

    /** 停止コマンド。 */
    fun stopCommand(): String = frame("CMD,STOP")

    /** 状態を 1 行にする（STM32 の Telemetry_Format と同じ形式。デモ用と、形式の確認用）。 */
    fun format(s: VehicleState): String {
        val d = s.distMm.joinToString(",") { (it ?: -1).toString() }
        val est = if (s.estimated) 1 else 0
        return frame("ST,${s.mode.code},$d,$est,${s.thetaMrad},${s.speedLeft},${s.speedRight}")
    }

    /**
     * 受信した 1 行を状態にする。形式かチェックサムが合わないときは null。
     * 末尾の改行(\r\n)はあってもなくてもよい。
     */
    fun parse(raw: String): VehicleState? {
        val line = raw.trimEnd('\r', '\n')
        if (line.length < 5 || line[0] != '$' || line[line.length - 3] != '*') return null

        val hex = line.substring(line.length - 2)
        if (!hex.all(::isHex)) return null
        val given = hex.toInt(16)

        val body = line.substring(1, line.length - 3)
        if (checksum(body) != given) return null

        val p = body.split(',')
        if (p.size != 10 || p[0] != "ST") return null

        val mode = Mode.entries.firstOrNull { it.code == p[1] } ?: return null
        val dist = (2..5).map { i ->
            val v = p[i].toIntOrNull() ?: return null
            when {
                v == -1 -> null          // 検出なし
                v < 0 -> return null
                else -> v
            }
        }
        val estimated = when (p[6]) {
            "1" -> true
            "0" -> false
            else -> return null
        }
        val theta = p[7].toIntOrNull() ?: return null
        val left = p[8].toIntOrNull() ?: return null
        val right = p[9].toIntOrNull() ?: return null
        return VehicleState(mode, dist, estimated, theta, left, right)
    }
}
