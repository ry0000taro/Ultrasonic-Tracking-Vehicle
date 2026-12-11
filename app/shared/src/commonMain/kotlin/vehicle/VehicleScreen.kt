package vehicle

import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Box
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxHeight
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.height
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.layout.size
import androidx.compose.foundation.layout.width
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.Button
import androidx.compose.material3.ButtonDefaults
import androidx.compose.material3.Card
import androidx.compose.material3.CardDefaults
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.StrokeCap
import androidx.compose.ui.graphics.drawscope.rotate
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import kotlin.math.PI
import kotlin.math.roundToInt

/** 追従対象を検出したとみなす距離（STM32 の CFG_DETECT_MAX_MM と同じ。目安の線として描く） */
private const val DETECT_MAX_MM = 300
/** 距離の棒グラフの右端 */
private const val BAR_MAX_MM = 1000

private val SENSOR_NAMES = listOf("外側左", "内側左", "内側右", "外側右")

private fun modeColor(m: Mode): Color = when (m) {
    Mode.FOLLOW -> Color(0xFF2E7D32)
    Mode.OBST -> Color(0xFFEF6C00)
    Mode.LOST -> Color(0xFFC62828)
    Mode.EMERG -> Color(0xFFB71C1C)
    Mode.STOP -> Color(0xFF546E7A)
    Mode.UNKNOWN -> Color(0xFF757575)
}

/**
 * 台車の状態の画面。状態(ui)を表示するだけで、通信のことは知らない。
 * @param onStop 停止ボタンが押されたとき
 */
@Composable
fun VehicleScreen(ui: UiState, onStop: () -> Unit, modifier: Modifier = Modifier) {
    MaterialTheme {
        Column(
            modifier = modifier.fillMaxWidth().padding(16.dp),
            verticalArrangement = Arrangement.spacedBy(12.dp),
        ) {
            StatusCard(ui)
            val v = ui.vehicle
            if (v == null) {
                Text("台車からのデータを待っています…", color = Color.Gray)
            } else {
                // 通信途絶のときは、最後の値をうすく表示する（古い値を最新と見間違えないように）
                Column(
                    verticalArrangement = Arrangement.spacedBy(12.dp),
                    modifier = if (ui.connected) Modifier else Modifier.background(Color(0x11000000)),
                ) {
                    DistanceCard(v, dimmed = !ui.connected)
                    Row(horizontalArrangement = Arrangement.spacedBy(12.dp)) {
                        HeadingCard(v, dimmed = !ui.connected, modifier = Modifier.weight(1f))
                        SpeedCard(v, dimmed = !ui.connected, modifier = Modifier.weight(1f))
                    }
                }
            }
            Button(
                onClick = onStop,
                enabled = ui.connected,
                colors = ButtonDefaults.buttonColors(containerColor = Color(0xFFC62828)),
                modifier = Modifier.fillMaxWidth().height(56.dp),
            ) { Text("停止コマンドを送る", fontSize = 18.sp) }
            Text(
                "受信 ${ui.okCount} 行 / 捨てた行 ${ui.badCount}",
                fontSize = 12.sp,
                color = Color.Gray,
            )
        }
    }
}

@Composable
private fun StatusCard(ui: UiState) {
    val v = ui.vehicle
    val mode = v?.mode
    val color = if (!ui.connected || mode == null) Color(0xFF9E9E9E) else modeColor(mode)
    val text = when {
        mode == null -> "接続待ち"
        !ui.connected -> "通信途絶(最後: ${mode.label})"
        else -> mode.label
    }
    Card(colors = CardDefaults.cardColors(containerColor = color), modifier = Modifier.fillMaxWidth()) {
        Row(
            modifier = Modifier.padding(16.dp).fillMaxWidth(),
            verticalAlignment = Alignment.CenterVertically,
            horizontalArrangement = Arrangement.SpaceBetween,
        ) {
            Text(text, color = Color.White, fontSize = 28.sp, fontWeight = FontWeight.Bold)
            Text(if (ui.connected) "● 受信中" else "○ 受信なし", color = Color.White, fontSize = 14.sp)
        }
    }
}

@Composable
private fun DistanceCard(v: VehicleState, dimmed: Boolean) {
    Card(modifier = Modifier.fillMaxWidth()) {
        Column(Modifier.padding(16.dp), verticalArrangement = Arrangement.spacedBy(8.dp)) {
            Text("超音波の距離 [mm]", fontWeight = FontWeight.Bold)
            v.distMm.forEachIndexed { i, d -> DistanceBar(SENSOR_NAMES[i], d, dimmed) }
            Text("縦線 = 検出の目安(${DETECT_MAX_MM}mm)", fontSize = 11.sp, color = Color.Gray)
        }
    }
}

@Composable
private fun DistanceBar(name: String, mm: Int?, dimmed: Boolean) {
    val frac = ((mm ?: 0).coerceIn(0, BAR_MAX_MM)).toFloat() / BAR_MAX_MM
    val detected = mm != null && mm <= DETECT_MAX_MM
    val barColor = when {
        mm == null -> Color.Transparent
        dimmed -> Color.Gray
        detected -> Color(0xFF2E7D32)
        else -> Color(0xFF78909C)
    }
    Row(verticalAlignment = Alignment.CenterVertically) {
        Text(name, modifier = Modifier.width(64.dp), fontSize = 14.sp)
        Box(
            Modifier.weight(1f).height(20.dp)
                .background(Color(0x14000000), RoundedCornerShape(4.dp)),
        ) {
            Box(Modifier.fillMaxHeight().fillMaxWidth(frac).background(barColor, RoundedCornerShape(4.dp)))
            // 検出の目安の縦線
            Box(
                Modifier.fillMaxHeight().fillMaxWidth(DETECT_MAX_MM.toFloat() / BAR_MAX_MM)
                    .padding(end = 0.dp),
            ) {
                Box(Modifier.align(Alignment.CenterEnd).fillMaxHeight().width(2.dp).background(Color(0x55000000)))
            }
        }
        Text(
            mm?.toString() ?: "--",
            modifier = Modifier.width(56.dp).padding(start = 8.dp),
            fontSize = 14.sp,
            color = if (mm == null) Color.Gray else Color.Unspecified,
        )
    }
}

@Composable
private fun HeadingCard(v: VehicleState, dimmed: Boolean, modifier: Modifier = Modifier) {
    Card(modifier = modifier) {
        Column(
            Modifier.padding(16.dp).fillMaxWidth(),
            horizontalAlignment = Alignment.CenterHorizontally,
            verticalArrangement = Arrangement.spacedBy(8.dp),
        ) {
            Text("向き θ", fontWeight = FontWeight.Bold)
            val color = if (dimmed || !v.estimated) Color.Gray else Color(0xFF1565C0)
            Canvas(Modifier.size(96.dp)) {
                val c = Offset(size.width / 2, size.height / 2)
                val len = size.height * 0.42f
                // 上が正面。θ が正(対象が右)のとき、矢印は右へ倒れる
                rotate(degrees = (v.thetaRad * 180f / PI.toFloat()), pivot = c) {
                    drawLine(color, Offset(c.x, c.y + len * 0.6f), Offset(c.x, c.y - len), strokeWidth = 8f, cap = StrokeCap.Round)
                    drawLine(color, Offset(c.x, c.y - len), Offset(c.x - 14f, c.y - len + 20f), strokeWidth = 8f, cap = StrokeCap.Round)
                    drawLine(color, Offset(c.x, c.y - len), Offset(c.x + 14f, c.y - len + 20f), strokeWidth = 8f, cap = StrokeCap.Round)
                }
            }
            val deg = (v.thetaRad * 180f / PI.toFloat() * 10).roundToInt() / 10f
            Text(if (v.estimated) "${deg}°" else "推定なし", fontSize = 16.sp)
        }
    }
}

@Composable
private fun SpeedCard(v: VehicleState, dimmed: Boolean, modifier: Modifier = Modifier) {
    Card(modifier = modifier) {
        Column(Modifier.padding(16.dp).fillMaxWidth(), verticalArrangement = Arrangement.spacedBy(8.dp)) {
            Text("速度 [mm/s]", fontWeight = FontWeight.Bold)
            val c = if (dimmed) Color.Gray else Color.Unspecified
            Text("左  ${v.speedLeft}", fontSize = 22.sp, color = c)
            Text("右  ${v.speedRight}", fontSize = 22.sp, color = c)
        }
    }
}
