package cn.hit.c1

import androidx.compose.foundation.Canvas
import androidx.compose.foundation.background
import androidx.compose.foundation.border
import androidx.compose.foundation.gestures.awaitEachGesture
import androidx.compose.foundation.gestures.awaitFirstDown
import androidx.compose.foundation.layout.*
import androidx.compose.foundation.shape.CircleShape
import androidx.compose.foundation.shape.RoundedCornerShape
import androidx.compose.material3.*
import androidx.compose.runtime.*
import androidx.compose.ui.Alignment
import androidx.compose.ui.Modifier
import androidx.compose.ui.draw.drawWithContent
import androidx.compose.ui.geometry.Offset
import androidx.compose.ui.graphics.Brush
import androidx.compose.ui.graphics.Color
import androidx.compose.ui.graphics.Path
import androidx.compose.ui.graphics.StrokeCap
import androidx.compose.ui.graphics.drawscope.Stroke
import androidx.compose.ui.input.pointer.PointerEventPass
import androidx.compose.ui.input.pointer.pointerInput
import androidx.compose.ui.text.font.FontFamily
import androidx.compose.ui.text.font.FontWeight
import androidx.compose.ui.text.style.TextOverflow
import androidx.compose.ui.unit.dp
import androidx.compose.ui.unit.sp
import kotlin.math.PI
import kotlin.math.cos
import kotlin.math.roundToInt
import kotlin.math.sin

private val Background = Color(0xFF0C141C)
private val Panel = Color(0xFF121F2A)
private val Border = Color(0xFF2B404D)
private val Ink = Color(0xFFEDF5F4)
private val Muted = Color(0xFF9AB0B9)
private val Teal = Color(0xFF66E4C8)
private val Blue = Color(0xFF83B8FF)
private val StopRed = Color(0xFFBE3D48)
private val CardShape = RoundedCornerShape(18.dp)

private enum class ControlPage(val label: String) { CHASSIS("底盘"), ARM("机械臂"), LINE("循迹"), AUTO("自动") }

@Composable
fun Controls(
    status: String, connected: Boolean, connect: () -> Unit,
    drive: (Int, Int, Int) -> Unit, moveArm: (Int, Int) -> Unit,
    stop: (Boolean) -> Unit, startLine: () -> Unit
) {
    var page by remember { mutableStateOf(ControlPage.CHASSIS) }
    var automatic by remember { mutableStateOf(false) }
    var translation by remember { mutableStateOf(Translation()) }
    var turn by remember { mutableIntStateOf(0) }
    var activePointers by remember { mutableIntStateOf(0) }
    var blocked by remember { mutableStateOf(false) }
    var generation by remember { mutableIntStateOf(0) }
    val currentDrive by rememberUpdatedState(drive)
    var base by remember { mutableIntStateOf(0) }
    var wrist by remember { mutableIntStateOf(90) }
    var tip by remember { mutableIntStateOf(90) }
    val currentStop by rememberUpdatedState(stop)

    fun reset(all: Boolean = false) {
        automatic = false
        generation++
        blocked = activePointers > 0
        translation = Translation()
        turn = 0
        currentStop(all)
    }
    fun sendDrive() {
        if (connected && !blocked) {
            if (translation.forward != 0 || translation.left != 0 || turn != 0) automatic = false
            currentDrive(translation.forward, translation.left, turn)
        }
    }

    MaterialTheme(colorScheme = darkColorScheme(primary = Teal, onPrimary = Background, surface = Panel, onSurface = Ink)) {
        Column(
            Modifier.fillMaxSize()
                .background(Brush.verticalGradient(listOf(Color(0xFF142531), Background, Background)))
                .pointerInput(Unit) {
                    awaitPointerEventScope {
                        while (true) {
                            val event = awaitPointerEvent(PointerEventPass.Initial)
                            activePointers = event.changes.count { it.pressed }
                            if (activePointers == 0) blocked = false
                        }
                    }
                }
                .systemBarsPadding()
                .padding(horizontal = 20.dp, vertical = 8.dp),
            verticalArrangement = Arrangement.spacedBy(8.dp)
        ) {
            Row(
                Modifier.fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(10.dp),
                verticalAlignment = Alignment.CenterVertically
            ) {
                Text("C1 · car2", color = Ink, fontSize = 23.sp, fontWeight = FontWeight.Bold)
                Spacer(Modifier.weight(1f))
                Box(Modifier.size(7.dp).background(if (connected) Teal else Muted, CircleShape))
                Text(status, color = if (connected) Teal else Muted, fontSize = 12.sp, maxLines = 1,
                    overflow = TextOverflow.Ellipsis, modifier = Modifier.widthIn(max = 150.dp))
                OutlinedButton(onClick = connect) { Text(if (connected) "连接管理" else "连接设备") }
                Button(
                    onClick = { reset(all = true) },
                    colors = ButtonDefaults.buttonColors(containerColor = StopRed, contentColor = Color.White)
                ) { Text("停止", fontWeight = FontWeight.Bold) }
            }

            Row(
                Modifier.fillMaxWidth(), verticalAlignment = Alignment.CenterVertically,
                horizontalArrangement = Arrangement.spacedBy(10.dp)
            ) {
                Row(Modifier.weight(1f), horizontalArrangement = Arrangement.spacedBy(6.dp)) {
                    ControlPage.entries.forEach { next ->
                        FilledTonalButton(
                            onClick = { if (page != next) { reset(); page = next } },
                            colors = ButtonDefaults.filledTonalButtonColors(
                                containerColor = if (page == next) Teal else Panel,
                                contentColor = if (page == next) Background else Muted
                            ),
                            contentPadding = PaddingValues(horizontal = 6.dp)
                        ) { Text(next.label, fontSize = 12.sp, maxLines = 1) }
                    }
                }
                if (page == ControlPage.ARM) key(generation) {
                    val enabled = connected && !blocked
                    Row(Modifier.weight(1f).background(Panel, CardShape).padding(horizontal = 10.dp),
                        horizontalArrangement = Arrangement.spacedBy(6.dp),
                        verticalAlignment = Alignment.CenterVertically) {
                        Text("3  夹爪", color = Ink, fontSize = 14.sp, fontWeight = FontWeight.Bold)
                        Button(enabled = enabled, modifier = Modifier.weight(1f),
                            contentPadding = PaddingValues(horizontal = 4.dp),
                            onClick = { moveArm(3, 50) }) { Text("闭合  50°") }
                        Button(enabled = enabled, modifier = Modifier.weight(1f),
                            contentPadding = PaddingValues(horizontal = 4.dp),
                            onClick = { moveArm(3, 0) }) { Text("打开  0°") }
                    }
                }
            }

            when (page) {
                ControlPage.AUTO -> Unit
                ControlPage.CHASSIS -> {
                    val stickGeneration = generation
                    Row(Modifier.weight(1f).fillMaxWidth(), horizontalArrangement = Arrangement.spacedBy(12.dp)) {
                        StickCard(
                            title = "平移", description = "前后 · 横移 · 45° 斜移",
                            readout = "前后 ${translation.forward}   横移 ${translation.left}",
                            enabled = connected && !blocked, generation = generation, horizontalOnly = false,
                            modifier = Modifier.weight(1f).fillMaxHeight()
                        ) { x, y ->
                            if (generation == stickGeneration) {
                                val next = DriveInput.translation(x, y)
                                if (translation != next) { translation = next; sendDrive() }
                            }
                        }
                        StickCard(
                            title = "原地转向", description = "左转 ←    → 右转",
                            readout = "转向 $turn",
                            enabled = connected && !blocked, generation = generation, horizontalOnly = true,
                            modifier = Modifier.weight(1f).fillMaxHeight()
                        ) { x, _ ->
                            if (generation == stickGeneration) {
                                val next = DriveInput.turn(x)
                                if (turn != next) { turn = next; sendDrive() }
                            }
                        }
                    }
                }
                ControlPage.LINE -> {
                    Column(
                        Modifier.weight(1f).fillMaxWidth().background(Panel, CardShape).border(1.dp, Border, CardShape),
                        verticalArrangement = Arrangement.Center, horizontalAlignment = Alignment.CenterHorizontally
                    ) {
                        Text(if (automatic) "已发送循迹启动指令" else "循迹模式", color = Ink, fontSize = 22.sp)
                        Button(enabled = connected && !blocked, onClick = {
                            if (automatic) reset() else { automatic = true; startLine() }
                        }) { Text(if (automatic) "停止循迹" else "启动循迹") }
                        Text("启动后松开摇杆即可保持循迹", color = Muted, fontSize = 12.sp)
                    }
                }
                ControlPage.ARM -> key(generation) {
                    val armGeneration = generation
                    val enabled = connected && !blocked
                    Column(Modifier.weight(1f).fillMaxWidth(),
                        verticalArrangement = Arrangement.spacedBy(6.dp)) {
                        Row(Modifier.weight(1f), horizontalArrangement = Arrangement.spacedBy(10.dp)) {
                            AnglePanel("0  底座旋转", base, enabled, Modifier.weight(1f)) {
                                if (armGeneration != generation) return@AnglePanel
                                base = it
                                moveArm(0, 180 - it)
                            }
                            ArmButtons("2  升降  ·  360°", enabled, Modifier.weight(1f),
                                listOf("上升" to 76, "下降" to 104), stopValue = 90
                            ) { if (armGeneration == generation) moveArm(2, it) }
                        }
                        Row(Modifier.weight(1f), horizontalArrangement = Arrangement.spacedBy(10.dp)) {
                            AnglePanel("1  手腕摆动", wrist, enabled, Modifier.weight(1f),
                                marks = listOf(30, 90, 150)) {
                                if (armGeneration != generation) return@AnglePanel
                                wrist = it
                                moveArm(1, it)
                            }
                            AnglePanel("4  末端旋转", tip, enabled, Modifier.weight(1f)) {
                                if (armGeneration != generation) return@AnglePanel
                                tip = it
                                moveArm(4, it)
                            }
                        }
                    }
                }
            }
        }
    }
}

@Composable
private fun ArmButtons(
    title: String, enabled: Boolean, modifier: Modifier,
    buttons: List<Pair<String, Int>>, stopValue: Int, send: (Int) -> Unit
) {
    var active by remember { mutableIntStateOf(stopValue) }
    val currentSend by rememberUpdatedState(send)
    Column(modifier.background(Panel, CardShape).padding(horizontal = 10.dp, vertical = 4.dp)) {
        Text(title, color = Ink, fontSize = 14.sp, fontWeight = FontWeight.Bold)
        Row(horizontalArrangement = Arrangement.spacedBy(6.dp)) {
            buttons.forEach { (label, value) ->
                val hold = if (enabled) Modifier.pointerInput(value) {
                    awaitEachGesture {
                        val down = awaitFirstDown(pass = PointerEventPass.Initial)
                        if (active != stopValue) return@awaitEachGesture
                        active = value
                        try {
                            currentSend(value)
                            while (true) {
                                val change = awaitPointerEvent(PointerEventPass.Initial)
                                    .changes.firstOrNull { it.id == down.id } ?: break
                                val pos = change.position
                                if (!change.pressed || pos.x < 0 || pos.y < 0 ||
                                    pos.x >= size.width || pos.y >= size.height) break
                            }
                        } finally {
                            active = stopValue
                            currentSend(stopValue)
                        }
                    }
                } else Modifier
                Button(enabled = enabled, modifier = Modifier.weight(1f).then(hold),
                    onClick = {},
                    contentPadding = PaddingValues(horizontal = 4.dp),
                    colors = ButtonDefaults.buttonColors(
                        containerColor = if (value == active) Teal else Border,
                        contentColor = if (value == active) Background else Ink
                    )
                ) { Text(label) }
            }
        }
    }
}

@Composable
private fun AnglePanel(
    title: String, angle: Int, enabled: Boolean, modifier: Modifier,
    marks: List<Int> = listOf(90), send: (Int) -> Unit
) {
    var preview by remember { mutableIntStateOf(angle) }
    var tapMark by remember { mutableStateOf<Int?>(null) }
    var lastSent by remember { mutableLongStateOf(-50L) }
    Column(modifier.background(Panel, CardShape).padding(horizontal = 12.dp, vertical = 4.dp)) {
        Row(verticalAlignment = Alignment.CenterVertically) {
            Text(title, color = Ink, fontSize = 14.sp, fontWeight = FontWeight.Bold)
            Spacer(Modifier.weight(1f))
            Text("实时发送  $preview°", color = Teal, fontSize = 13.sp)
        }
        Slider(value = preview.toFloat(), enabled = enabled, valueRange = 0f..180f,
            modifier = Modifier.fillMaxWidth()
                .drawWithContent {
                    drawContent()
                    for (mark in marks) {
                        val point = Offset(size.width * mark / 180f, center.y)
                        drawCircle(Panel, 5.dp.toPx(), point)
                        drawCircle(if (enabled) Teal else Muted, 3.5.dp.toPx(), point)
                    }
                }
                .pointerInput(enabled, marks) {
                    if (!enabled) return@pointerInput
                    awaitEachGesture {
                        val down = awaitFirstDown(pass = PointerEventPass.Initial)
                        tapMark = marks.firstOrNull {
                            kotlin.math.abs(down.position.x - size.width * it / 180f) <= 18.dp.toPx()
                        }
                        while (tapMark != null) {
                            val change = awaitPointerEvent(PointerEventPass.Initial)
                                .changes.firstOrNull { it.id == down.id } ?: break
                            if ((change.position - down.position).getDistance() > viewConfiguration.touchSlop) {
                                tapMark = null
                            }
                            if (!change.pressed) break
                        }
                    }
                },
            onValueChange = {
                preview = tapMark ?: it.roundToInt()
                // 拖动时每 50 ms 发送一次，松手立即发送。
                val now = android.os.SystemClock.elapsedRealtime()
                if (enabled && tapMark == null && preview != angle && now - lastSent >= 50L) {
                    lastSent = now
                    send(preview)
                }
            },
            onValueChangeFinished = {
                preview = tapMark ?: preview
                tapMark = null
                if (enabled) send(preview)
            })
    }
}

@Composable
private fun StickCard(
    title: String, description: String, readout: String, enabled: Boolean,
    generation: Int, horizontalOnly: Boolean, modifier: Modifier, onMove: (Float, Float) -> Unit
) {
    val accent = if (horizontalOnly) Blue else Teal
    var position by remember { mutableStateOf(Offset.Zero) }
    LaunchedEffect(generation, enabled) { position = Offset.Zero }

    Column(
        modifier.background(Panel, CardShape).border(1.dp, Border, CardShape).padding(horizontal = 14.dp, vertical = 9.dp),
        verticalArrangement = Arrangement.spacedBy(3.dp)
    ) {
        Row(Modifier.fillMaxWidth(), verticalAlignment = Alignment.CenterVertically) {
            Column(Modifier.weight(1f)) {
                Text(title, color = Ink, fontSize = 17.sp, fontWeight = FontWeight.Bold)
                Text(description, color = Muted, fontSize = 11.sp)
            }
            Text(readout, color = accent, fontSize = 12.sp, fontFamily = FontFamily.Monospace, maxLines = 1)
        }
        BoxWithConstraints(Modifier.weight(1f).fillMaxWidth(), contentAlignment = Alignment.Center) {
            val shortSide = minOf(maxWidth, maxHeight)
            val stickWidth = if (horizontalOnly) minOf(maxWidth, shortSide * 1.7f) else shortSide
            Canvas(Modifier.width(stickWidth).height(shortSide).pointerInput(enabled, generation, horizontalOnly) {
                if (!enabled) return@pointerInput
                awaitEachGesture {
                    val down = awaitFirstDown()
                    val cx = size.width / 2f
                    val cy = size.height / 2f
                    val travel = if (horizontalOnly) size.width * 0.36f else minOf(cx, cy) * 0.72f
                    fun update(point: Offset) {
                        val x = (point.x - cx) / travel
                        val y = if (horizontalOnly) 0f else (point.y - cy) / travel
                        position = if (horizontalOnly) {
                            Offset(-DriveInput.turn(x) / 100f, 0f)
                        } else {
                            val value = DriveInput.translation(x, y)
                            Offset(-value.left / 100f, -value.forward / 100f)
                        }
                        onMove(x, y)
                    }
                    try {
                        down.consume()
                        update(down.position)
                        do {
                            val change = awaitPointerEvent().changes.firstOrNull { it.id == down.id } ?: break
                            if (change.pressed) {
                                update(change.position)
                                change.consume()
                            }
                        } while (change.pressed)
                    } finally {
                        position = Offset.Zero
                        onMove(0f, 0f)
                    }
                }
            }) {
                val radius = size.minDimension / 2f
                val accentInk = accent.copy(alpha = if (enabled) 1f else 0.38f)
                val travel = if (horizontalOnly) size.width * 0.36f else radius * 0.72f
                if (horizontalOnly) {
                    drawLine(Border, center - Offset(travel, 0f), center + Offset(travel, 0f), 14.dp.toPx(), StrokeCap.Round)
                    drawLine(accentInk.copy(alpha = 0.5f), center - Offset(travel, 0f), center + Offset(travel, 0f), 1.dp.toPx())
                    drawCircle(accentInk, 3.dp.toPx(), center - Offset(travel, 0f))
                    drawCircle(accentInk, 3.dp.toPx(), center + Offset(travel, 0f))
                } else {
                    val gate = Path()
                    for (i in 0..7) {
                        val theta = i * PI / 4
                        val vector = Offset(cos(theta).toFloat(), sin(theta).toFloat())
                        val rim = center + vector * (radius * 0.95f)
                        if (i == 0) gate.moveTo(rim.x, rim.y) else gate.lineTo(rim.x, rim.y)
                        drawLine(Border, center + vector * (radius * 0.34f), center + vector * (radius * 0.74f), 1.dp.toPx())
                        drawCircle(accentInk.copy(alpha = 0.65f), 2.dp.toPx(), center + vector * (radius * 0.85f))
                    }
                    gate.close()
                    drawPath(gate, Border, style = Stroke(1.dp.toPx()))
                    drawCircle(Border, radius * 0.36f, style = Stroke(1.dp.toPx()))
                }
                val knob = center + position * travel
                drawCircle(Background, radius * 0.27f, knob)
                drawCircle(accentInk, radius * 0.25f, knob, style = Stroke(2.dp.toPx()))
                drawCircle(accentInk.copy(alpha = 0.22f), radius * 0.21f, knob)
            }
        }
    }
}
