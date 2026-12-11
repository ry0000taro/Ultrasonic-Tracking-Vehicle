package vehicle

import androidx.compose.foundation.layout.Arrangement
import androidx.compose.foundation.layout.Column
import androidx.compose.foundation.layout.Row
import androidx.compose.foundation.layout.fillMaxSize
import androidx.compose.foundation.layout.fillMaxWidth
import androidx.compose.foundation.layout.padding
import androidx.compose.foundation.rememberScrollState
import androidx.compose.foundation.verticalScroll
import androidx.compose.material3.Button
import androidx.compose.material3.MaterialTheme
import androidx.compose.material3.OutlinedButton
import androidx.compose.material3.Text
import androidx.compose.runtime.Composable
import androidx.compose.runtime.DisposableEffect
import androidx.compose.runtime.collectAsState
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.remember
import androidx.compose.runtime.setValue
import androidx.compose.ui.Modifier
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import androidx.compose.ui.window.Window
import androidx.compose.ui.window.application
import androidx.compose.ui.window.rememberWindowState
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.SupervisorJob
import kotlinx.coroutines.cancel

fun main() = application {
    Window(
        onCloseRequest = ::exitApplication,
        title = "台車モニタ",
        state = rememberWindowState(width = 520.dp, height = 860.dp),
    ) {
        App()
    }
}

/** 接続中の通信。VehicleModel と、それを動かすコルーチンの範囲をまとめて持つ。 */
private class Session(source: LineSource) {
    private val scope = CoroutineScope(SupervisorJob() + Dispatchers.Default)
    val model = VehicleModel(source, scope).also { it.start() }
    fun close() {
        model.stop()
        scope.cancel()
    }
}

@Composable
private fun App() {
    var session by remember { mutableStateOf<Session?>(null) }
    var error by remember { mutableStateOf<String?>(null) }

    DisposableEffect(Unit) { onDispose { session?.close() } }

    MaterialTheme {
        val s = session
        if (s == null) {
            PortPicker(
                error = error,
                onDemo = { error = null; session = Session(FakeSource()) },
                onPort = { name ->
                    SerialLineSource.open(name)
                        .onSuccess { error = null; session = Session(it) }
                        .onFailure { error = it.message ?: "開けませんでした" }
                },
            )
        } else {
            val ui by s.model.state.collectAsState()
            Column(Modifier.fillMaxSize().verticalScroll(rememberScrollState())) {
                VehicleScreen(ui, onStop = { s.model.sendStop() })
                OutlinedButton(
                    onClick = { s.close(); session = null },
                    modifier = Modifier.padding(horizontal = 16.dp).fillMaxWidth(),
                ) { Text("切断して、ポートの選択に戻る") }
            }
        }
    }
}

@Composable
private fun PortPicker(error: String?, onDemo: () -> Unit, onPort: (String) -> Unit) {
    var ports by remember { mutableStateOf(SerialLineSource.availablePorts()) }
    Column(
        Modifier.fillMaxSize().padding(16.dp).verticalScroll(rememberScrollState()),
        verticalArrangement = Arrangement.spacedBy(12.dp),
    ) {
        Text("台車モニタ", fontSize = 28.sp)
        Text("台車(ST-Link の仮想 COM)をつなぐポートを選んでください。ターミナルソフトは閉じておいてください。", fontSize = 14.sp)
        if (error != null) Text(error, color = Color(0xFFC62828))

        if (ports.isEmpty()) Text("ポートが見つかりません。", color = Color.Gray)
        ports.forEach { (name, description) ->
            Button(onClick = { onPort(name) }, modifier = Modifier.fillMaxWidth()) { Text("$name  ($description)") }
        }
        Row(horizontalArrangement = Arrangement.spacedBy(12.dp)) {
            OutlinedButton(onClick = { ports = SerialLineSource.availablePorts() }) { Text("ポートを探し直す") }
            OutlinedButton(onClick = onDemo) { Text("デモ(擬似データ)") }
        }
    }
}
