package vehicle

import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.flow
import kotlin.math.PI
import kotlin.math.roundToInt
import kotlin.math.sin

/**
 * 実機がなくても画面を動かすための、擬似データ。台車と同じ形式の行を 100ms ごとに流す。
 * 20 秒で 1 周する: 停止 → 追従(距離と向きがゆれる) → 障害物 → 見失い → 緊急停止。
 * 停止コマンドを受け取ると、停止中になる。ときどき、台車のメニューの文字と、壊れた行も混ぜる。
 */
class FakeSource(private val periodMs: Long = 100) : LineSource {
    private var stopped = false

    override val lines: Flow<String> = flow {
        var tick = 0L
        while (true) {
            val t = (tick * periodMs) / 1000.0           // 経過秒
            val phase = t % 20.0
            emit(Telemetry.format(scenario(phase)).trimEnd('\n').let { if (tick % 50L == 49L) corrupt(it) else it })
            if (tick % 100L == 0L) emit("# t=${(t * 1000).roundToInt()} ms  (fake)")
            tick++
            delay(periodMs)
        }
    }

    override suspend fun send(text: String) {
        if (text.startsWith("\$CMD,STOP")) stopped = true
    }

    override fun close() {}

    private fun scenario(phase: Double): VehicleState {
        if (stopped) return VehicleState(Mode.STOP, listOf(null, null, null, null), false, 0, 0, 0)
        val wave = sin(phase * 2 * PI / 4)               // -1..1、4 秒周期
        return when {
            phase < 3 -> VehicleState(Mode.STOP, listOf(null, null, null, null), false, 0, 0, 0)
            phase < 12 -> {
                val d = (200 + 60 * wave).roundToInt()
                val theta = (300 * wave).roundToInt()      // ±0.3 rad
                val v = (150 + 50 * wave).roundToInt()
                VehicleState(Mode.FOLLOW, listOf(d + 30, d, d + 10, d + 40), true, theta, v - theta / 10, v + theta / 10)
            }
            phase < 15 -> VehicleState(Mode.OBST, listOf(250, 90, 100, 260), true, 0, 0, 0)
            phase < 18 -> VehicleState(Mode.LOST, listOf(null, null, null, null), false, 0, 0, 0)
            else -> VehicleState(Mode.EMERG, listOf(400, null, null, 380), false, 0, 0, 0)
        }
    }

    /** チェックサムを壊して、受信側が捨てるかを確かめる */
    private fun corrupt(line: String): String = line.dropLast(1) + (if (line.last() == '0') '1' else '0')
}
