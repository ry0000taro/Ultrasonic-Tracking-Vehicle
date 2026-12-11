package vehicle

import kotlin.test.Test
import kotlin.test.assertEquals
import kotlin.test.assertNotNull
import kotlin.test.assertNull
import kotlin.test.assertTrue

class TelemetryTest {
    // STM32 側のテスト(test/test_telemetry.c)と同じ文字列。両側の形式がそろっていることの確認
    private val sample = "\$ST,FOLLOW,412,380,395,430,1,-120,150,148*18\n"

    @Test
    fun checksumMatchesFirmwareValues() {
        assertEquals(0x41, Telemetry.checksum("A"))
        assertEquals(0x7E, Telemetry.checksum("CMD,STOP"))
        assertEquals(0x00, Telemetry.checksum(""))
        assertEquals(0x00, Telemetry.checksum("AA"))
    }

    @Test
    fun stopCommandMatchesFirmware() {
        assertEquals("\$CMD,STOP*7E\n", Telemetry.stopCommand())
    }

    @Test
    fun parsesSampleFromFirmware() {
        val v = assertNotNull(Telemetry.parse(sample))
        assertEquals(Mode.FOLLOW, v.mode)
        assertEquals(listOf(412, 380, 395, 430), v.distMm)
        assertTrue(v.estimated)
        assertEquals(-120, v.thetaMrad)
        assertEquals(-0.12f, v.thetaRad, 1e-6f)
        assertEquals(150, v.speedLeft)
        assertEquals(148, v.speedRight)
    }

    @Test
    fun acceptsLineWithoutNewlineAndWithCrLf() {
        assertNotNull(Telemetry.parse(sample.trimEnd('\n')))
        assertNotNull(Telemetry.parse(sample.trimEnd('\n') + "\r\n"))
    }

    @Test
    fun minusOneDistanceIsNull() {
        val v = assertNotNull(Telemetry.parse(Telemetry.frame("ST,STOP,-1,300,-1,-1,0,0,0,0")))
        assertEquals(listOf(null, 300, null, null), v.distMm)
        assertEquals(false, v.estimated)
    }

    @Test
    fun allModesRoundTrip() {
        for (m in Mode.entries) {
            val s = VehicleState(m, listOf(1, null, 3, 4), true, -5, 6, -7)
            assertEquals(s, Telemetry.parse(Telemetry.format(s)), "mode=$m")
        }
    }

    @Test
    fun formatMatchesFirmwareSample() {
        val s = VehicleState(Mode.FOLLOW, listOf(412, 380, 395, 430), true, -120, 150, 148)
        assertEquals(sample, Telemetry.format(s))
    }

    @Test
    fun rejectsBrokenLines() {
        assertNull(Telemetry.parse(""))
        assertNull(Telemetry.parse("# t=100 ms  FOLLOW"))
        assertNull(Telemetry.parse(sample.replace("*18", "*19")))             // チェックサム違い
        assertNull(Telemetry.parse(sample.replace("*18", "*1")))              // 桁が足りない
        assertNull(Telemetry.parse(sample.replace("*18", "*+8")))             // 16 進でない
        assertNull(Telemetry.parse(sample.substring(1)))                       // $ なし
        assertNull(Telemetry.parse(sample.replace("*18", "")))                 // * なし
        assertNull(Telemetry.parse(Telemetry.frame("ST,FOLLOW,1,2,1,0,0,0,0")))          // 項目が足りない
        assertNull(Telemetry.parse(Telemetry.frame("ST,FOLLOW,1,2,3,4,5,0,0,0")))        // 推定が 0/1 でない
        assertNull(Telemetry.parse(Telemetry.frame("ST,FOLLOW,1,2,3,4,1,0,0,0,0")))      // 項目が多すぎる
        assertNull(Telemetry.parse(Telemetry.frame("ST,WHAT,1,2,3,4,1,0,0,0")))          // 知らない状態
        assertNull(Telemetry.parse(Telemetry.frame("ST,FOLLOW,x,2,3,4,1,0,0,0")))        // 数字でない
        assertNull(Telemetry.parse(Telemetry.frame("ST,FOLLOW,-5,2,3,4,1,0,0,0")))       // -1 以外の負の距離
        assertNull(Telemetry.parse(Telemetry.frame("CMD,STOP")))                          // コマンドは状態ではない
    }

    @Test
    fun unknownModeFromFirmwareIsAccepted() {
        // 台車は、範囲外の表示モードを "?" で送る
        val v = assertNotNull(Telemetry.parse(Telemetry.frame("ST,?,1,2,3,4,1,0,0,0")))
        assertEquals(Mode.UNKNOWN, v.mode)
    }
}
