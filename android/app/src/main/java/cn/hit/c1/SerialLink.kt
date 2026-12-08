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
                        changed("已连接 $label", true)
                    }
                }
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

    /** Servo targets are one-shot commands so the 50 ms watchdog never repeats them. */
    @Synchronized fun arm(index: Int, angle: Int) {
        if (!ready || index !in 0..4) return
        enqueueFrame("A,$index,${angle.coerceIn(0, 180)}\n")
    }

    /** Neutral J heartbeats keep the link alive while the firmware follows the line. */
    @Synchronized fun startLine() {
        if (!ready) return
        lineRequested = true
        command = "J,0,0,0\n"
        stopPending = false
        enqueueFrame("S\nL,1\n")
    }

    /** Stop line mode before stopping chassis motion. */
    @Synchronized fun stopLineAndMotion() {
        val target = socket ?: return
        lineRequested = false
        command = "J,0,0,0\n"
        stopPending = false
        writer.execute {
            try {
                target.outputStream.write("L,0\nS\n".toByteArray(Charsets.US_ASCII))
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

    @Synchronized fun audio(frame: String) {
        if (!ready) return
        val target = socket ?: return
        writer.execute {
            if (ready && socket === target) {
                try {
                    target.outputStream.write(frame.toByteArray(Charsets.US_ASCII))
                } catch (e: Exception) {
                    failed(target, "连接已断开")
                }
            }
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
        old?.let { target ->
            writer.execute {
                try { target.outputStream.write("L,0\nS\n".toByteArray(Charsets.US_ASCII)) }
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
