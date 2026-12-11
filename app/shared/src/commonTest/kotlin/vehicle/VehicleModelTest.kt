package vehicle

import kotlinx.coroutines.ExperimentalCoroutinesApi
import kotlinx.coroutines.flow.Flow
import kotlinx.coroutines.flow.MutableSharedFlow
import kotlinx.coroutines.test.advanceTimeBy
import kotlinx.coroutines.test.runCurrent
import kotlinx.coroutines.test.runTest
import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertFalse
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertTrue

private class TestSource : LineSource {
    val flow = MutableSharedFlow<String>(extraBufferCapacity = 64)
    val sent = mutableListOf<String>()
    var closed = false
    override val lines: Flow<String> get() = flow
    override suspend fun send(text: String) { sent += text }
    override fun close() { closed = true }
}

@OptIn(ExperimentalCoroutinesApi::class)
class VehicleModelTest {
    private val good = Telemetry.format(VehicleState(Mode.FOLLOW, listOf(400, 380, 395, 430), true, 100, 150, 148)).trimEnd('\n')

    @Test
    fun startsWithNothingReceived() = runTest {
        val model = VehicleModel(TestSource(), backgroundScope, nowMs = { testScheduler.currentTime })
        assertNull(model.state.value.vehicle)
        assertFalse(model.state.value.connected)
    }

    @Test
    fun receivedLineBecomesState() = runTest {
        val src = TestSource()
        val model = VehicleModel(src, backgroundScope, nowMs = { testScheduler.currentTime })
        model.start(); runCurrent()

        src.flow.tryEmit(good); runCurrent()

        val ui = model.state.value
        assertEquals(Mode.FOLLOW, assertNotNull(ui.vehicle).mode)
        assertTrue(ui.connected)
        assertEquals(1, ui.okCount)
        assertEquals(0, ui.badCount)
    }

    @Test
    fun becomesDisconnectedWhenNothingArrives_andRecovers() = runTest {
        val src = TestSource()
        val model = VehicleModel(src, backgroundScope, nowMs = { testScheduler.currentTime }, staleMs = 300)
        model.start(); runCurrent()
        src.flow.tryEmit(good); runCurrent()
        assertTrue(model.state.value.connected)

        advanceTimeBy(250); runCurrent()
        assertTrue(model.state.value.connected)                    // 液晶の描画で台車が止まる程度なら、途絶にしない

        advanceTimeBy(300); runCurrent()
        assertFalse(model.state.value.connected)                   // 通信途絶
        assertNotNull(model.state.value.vehicle)                   // 最後の値は残す

        src.flow.tryEmit(good); runCurrent()
        assertTrue(model.state.value.connected)                    // また届いたら戻る
    }

    @Test
    fun ignoresMenuLines_andCountsBrokenOnes() = runTest {
        val src = TestSource()
        val model = VehicleModel(src, backgroundScope, nowMs = { testScheduler.currentTime })
        model.start(); runCurrent()

        src.flow.tryEmit("# t=100 ms  FOLLOW")                     // 台車のメニューの文字は数えない
        src.flow.tryEmit("[RUN d] Production run")
        src.flow.tryEmit(good.dropLast(1) + (if (good.last() == '0') '1' else '0'))   // チェックサムを壊した $ の行
        runCurrent()

        val ui = model.state.value
        assertNull(ui.vehicle)
        assertEquals(0, ui.okCount)
        assertEquals(1, ui.badCount)
        assertFalse(ui.connected)
    }

    @Test
    fun sendStopSendsTheStopCommand() = runTest {
        val src = TestSource()
        val model = VehicleModel(src, backgroundScope, nowMs = { testScheduler.currentTime })
        model.sendStop(); runCurrent()
        assertEquals(listOf("\$CMD,STOP*7E\n"), src.sent)
    }

    @Test
    fun stopClosesTheSource() = runTest {
        val src = TestSource()
        val model = VehicleModel(src, backgroundScope, nowMs = { testScheduler.currentTime })
        model.start(); runCurrent()
        model.stop()
        assertTrue(src.closed)
    }
}
