package cn.hit.c1

import android.annotation.SuppressLint
import android.app.Notification
import android.app.NotificationChannel
import android.app.NotificationManager
import android.app.PendingIntent
import android.app.Service
import android.bluetooth.BluetoothManager
import android.content.Intent
import android.os.Binder
import android.os.PowerManager
import androidx.compose.runtime.getValue
import androidx.compose.runtime.mutableStateOf
import androidx.compose.runtime.setValue

class LinkService : Service() {
    inner class LocalBinder : Binder() {
        val service get() = this@LinkService
    }

    private val binder = LocalBinder()
    private val cpu by lazy {
        getSystemService(PowerManager::class.java)
            .newWakeLock(PowerManager.PARTIAL_WAKE_LOCK, "C1:BluetoothHeartbeat")
    }
    internal lateinit var link: SerialLink
        private set
    var status by mutableStateOf("未连接")
        private set
    var connected by mutableStateOf(false)
        private set

    override fun onBind(intent: Intent) = binder

    override fun onCreate() {
        super.onCreate()
        getSystemService(NotificationManager::class.java).createNotificationChannel(
            NotificationChannel("link", "蓝牙连接", NotificationManager.IMPORTANCE_LOW)
        )
        link = SerialLink { message, live ->
            status = message
            connected = live
            if (live) showNotification(message) else endSession()
        }
    }

    private fun showNotification(title: String) {
        val open = PendingIntent.getActivity(this, 0,
            Intent(this, MainActivity::class.java).addFlags(Intent.FLAG_ACTIVITY_CLEAR_TOP or Intent.FLAG_ACTIVITY_SINGLE_TOP),
            PendingIntent.FLAG_IMMUTABLE)
        val disconnect = PendingIntent.getService(this, 0,
            Intent(this, LinkService::class.java).setAction("disconnect"), PendingIntent.FLAG_IMMUTABLE)
        startForeground(1, Notification.Builder(this, "link")
            .setSmallIcon(R.drawable.ic_c1_dual)
            .setContentTitle(title)
            .setContentText("后台保持心跳 · 断开 2 秒后夹爪打开")
            .setContentIntent(open)
            .setOngoing(true)
            .setOnlyAlertOnce(true)
            .addAction(Notification.Action.Builder(null, "断开", disconnect).build())
            .build())
    }

    @SuppressLint("MissingPermission", "WakelockTimeout")
    override fun onStartCommand(intent: Intent?, flags: Int, startId: Int): Int {
        val address = intent?.getStringExtra("address")
        if (address == null) {
            status = "未连接"
            endSession()
            return START_NOT_STICKY
        }
        try {
            showNotification("正在连接车载蓝牙")
            // 息屏后仍须每 50 ms 发送心跳，断开即释放。
            if (!cpu.isHeld) cpu.acquire()
            val device = getSystemService(BluetoothManager::class.java).adapter.getRemoteDevice(address)
            connected = false
            status = "正在连接 " + (device.name ?: address)
            link.connect(device)
        } catch (_: Exception) {
            status = "无法连接，请检查蓝牙和附近设备权限"
            endSession()
        }
        return START_NOT_STICKY
    }

    private fun endSession() {
        connected = false
        link.disconnect()
        if (cpu.isHeld) cpu.release()
        stopForeground(STOP_FOREGROUND_REMOVE)
        stopSelf()
    }

    override fun onDestroy() {
        link.close()
        if (cpu.isHeld) cpu.release()
        super.onDestroy()
    }
}
