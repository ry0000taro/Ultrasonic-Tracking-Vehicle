package vehicle

import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Job
import kotlinx.coroutines.delay
import kotlinx.coroutines.flow.MutableStateFlow
import kotlinx.coroutines.flow.StateFlow
import kotlinx.coroutines.flow.asStateFlow
import kotlinx.coroutines.flow.catch
import kotlinx.coroutines.flow.update
import kotlinx.coroutines.launch
import kotlin.time.TimeSource

/**
 * 受信した行を状態にして、画面に渡す。
 *
 *   LineSource.lines → Telemetry.parse → state(StateFlow) → 画面(collectAsState)
 *
 * 画面は state を見ているだけでよい。値が変わると自動で描き直される。
 *
 * @param nowMs 現在時刻 [ms]。通信途絶の判定に使う。テストでは差し替える。
 * @param staleMs これだけ受信がなければ通信途絶とする。液晶の描画で台車が約 0.12 秒止まるので、それより長くする。
 */
class VehicleModel(
    private val source: LineSource,
    private val scope: CoroutineScope,
    private val nowMs: () -> Long = defaultClock(),
    private val staleMs: Long = 300,
    private val checkPeriodMs: Long = 100,
) {
    private val _state = MutableStateFlow(UiState())
    val state: StateFlow<UiState> = _state.asStateFlow()

    private val lastReceivedMs = MutableStateFlow<Long?>(null)   // スレッドをまたいで読み書きするので StateFlow に入れる
    private var jobs: List<Job> = emptyList()

    /** 受信と、通信途絶の監視を始める。 */
    fun start() {
        if (jobs.isNotEmpty()) return
        val reader = scope.launch {
            source.lines
                .catch { /* 通信が切れた。途絶の監視が connected を false にする */ }
                .collect { onLine(it) }
        }
        val watcher = scope.launch {
            while (true) {
                delay(checkPeriodMs)
                val last = lastReceivedMs.value
                val alive = last != null && nowMs() - last <= staleMs
                _state.update { if (it.connected == alive) it else it.copy(connected = alive) }
            }
        }
        jobs = listOf(reader, watcher)
    }

    /** 止める。通信も閉じる。 */
    fun stop() {
        jobs.forEach { it.cancel() }
        jobs = emptyList()
        source.close()
    }

    /** 台車へ停止コマンドを送る。 */
    fun sendStop() {
        scope.launch { runCatching { source.send(Telemetry.stopCommand()) } }
    }

    private fun onLine(line: String) {
        // 台車のメニューの文字(# ...)など、$ で始まらない行は、画面には関係ないので無視する
        if (!line.startsWith("$")) return
        val v = Telemetry.parse(line)
        if (v == null) {
            _state.update { it.copy(badCount = it.badCount + 1) }
            return
        }
        lastReceivedMs.value = nowMs()
        _state.update { it.copy(vehicle = v, connected = true, okCount = it.okCount + 1) }
    }

    companion object {
        private fun defaultClock(): () -> Long {
            val origin = TimeSource.Monotonic.markNow()
            return { origin.elapsedNow().inWholeMilliseconds }
        }
    }
}
