package cn.hit.c1

import android.annotation.SuppressLint
import android.bluetooth.BluetoothDevice
import android.bluetooth.BluetoothSocket
import android.os.Handler
import android.os.Looper
import java.io.IOException
import java.util.UUID
import java.util.concurrent.Executors
import java.util.concurrent.TimeUnit

/** One writer serializes RFCOMM frames. Input changes replace pending motion. */
@SuppressLint("MissingPermission")
internal class SerialLink(private val changed: (String, Boolean) -> Unit) {
    private val main = Handler(Looper.getMainLooper())
    private val connector = Executors.newSingleThreadExecutor()
    private val writer = Executors.newSingleThreadScheduledExecutor()
    @Volatile private var socket: BluetoothSocket? = null
    @Volatile private var ready = false
    private var command = "J,0,0,0\n"
    private var stopPending = true
    private var wakePending = false
    private var lineRequested = false
    private val armMotion = IntArray(5)
    // S 只停底盘，五轴分别回中。
    private val stopAll = "S\n" + armMotion.indices.joinToString("") { "H,$it,90\n" }

    init {
        // 每 50 ms 重发当前运动指令，供车端判断遥控是否失联。
        writer.scheduleWithFixedDelay({ transmit() }, 0, 50, TimeUnit.MILLISECONDS)
    }

    fun connect(device: BluetoothDevice) {
        disconnect()
        val target = device.createRfcommSocketToServiceRecord(
            UUID.fromString("00001101-0000-1000-8000-00805F9B34FB"))
        val label = device.name ?: device.address
        socket = target
        changed("正在连接 $label", false)
        connector.execute {
            try {
                target.connect()
                main.post {
                    if (socket === target) {
                        ready = true
                        enqueueFrame(stopAll)
                        changed("已连接 $label", true)
                    }
                }
                // 持续读取 H 指令回报，避免接收区积压。
                val buffer = ByteArray(256)
                while (socket === target && target.inputStream.read(buffer) >= 0) {}
                failed(target, "连接已断开")
            } catch (e: Exception) {
                failed(target, "连接失败，请检查模块配对和供电")
            }
        }
    }

    @Synchronized fun update(frame: String) {
        if (!ready) return
        val isManualDrive = frame.startsWith("J,") && frame != "J,0,0,0\n"
        if (lineRequested && isManualDrive) lineRequested = false
        command = if (frame == "S\n") "J,0,0,0\n" else frame
        if (frame == "S\n") stopPending = true
        if (!wakePending) {
            wakePending = true
            writer.execute {
                synchronized(this) { wakePending = false }
                transmit()
            }
        }
    }

    /** Send the requested direction while held, or zero immediately on release. */
    @Synchronized fun arm(index: Int, direction: Int) {
        if (!ready || index !in 0..4 || direction !in -1..1) return
        if (armMotion[index] == direction) return
        armMotion[index] = direction
        // 104 / 76 对应约 1656 / 1344 us，松手重发一次中位。
        val angle = 90 + 14 * direction
        val frame = "H,$index,$angle\n"
        enqueueFrame(if (direction == 0) frame + frame else frame)
    }

    /** Neutral J heartbeats keep the link alive while the firmware follows the line. */
    @Synchronized fun startLine() {
        if (!ready) return
        lineRequested = true
        command = "J,0,0,0\n"
        stopPending = false
        enqueueFrame("S\nA\n")
    }

    /** Stop line mode before stopping chassis motion. */
    @Synchronized fun stopLineAndMotion() {
        val target = socket ?: return
        lineRequested = false
        command = "J,0,0,0\n"
        stopPending = false
        armMotion.fill(0)
        writer.execute {
            try {
                target.outputStream.write(stopAll.toByteArray(Charsets.US_ASCII))
            } catch (_: Exception) {
                failed(target, "连接已断开")
            }
        }
    }

    private fun enqueueFrame(frame: String) {
        val target = socket ?: return
        writer.execute {
            if (ready && socket === target) writeFrame(target, frame)
        }
    }

    private fun transmit() {
        val target: BluetoothSocket
        val frame: String
        synchronized(this) {
            if (!ready) return
            target = socket ?: return
            // 即使停止帧之后已经收到新摇杆值，也先发送一次停止帧。
            frame = if (stopPending) "S\n" else command
            stopPending = false
        }
        writeFrame(target, frame)
    }

    private fun writeFrame(target: BluetoothSocket, frame: String) {
        try { target.outputStream.write(frame.toByteArray(Charsets.US_ASCII)) }
        catch (_: Exception) { failed(target, "连接已断开") }
    }

    private fun failed(target: BluetoothSocket, message: String) {
        main.post {
            if (socket === target) {
                disconnect()
                changed(message, false)
            }
        }
    }

    @Synchronized fun disconnect() {
        ready = false
        val old = socket
        socket = null
        command = "J,0,0,0\n"
        stopPending = true
        lineRequested = false
        armMotion.fill(0)
        old?.let { target ->
            writer.execute {
                try { target.outputStream.write(stopAll.toByteArray(Charsets.US_ASCII)) }
                catch (_: Exception) {}
                try { target.close() } catch (_: IOException) {}
            }
        }
    }

    fun close() {
        disconnect()
        connector.shutdownNow()
        writer.shutdown()
    }
}
