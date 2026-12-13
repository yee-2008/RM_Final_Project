package cn.hit.c1

import android.Manifest
import android.annotation.SuppressLint
import android.app.AlertDialog
import android.bluetooth.BluetoothManager
import android.content.ComponentName
import android.content.Intent
import android.content.ServiceConnection
import android.content.pm.PackageManager
import android.os.IBinder
import android.os.Build
import android.os.Bundle
import android.view.WindowManager
import androidx.activity.ComponentActivity
import androidx.activity.compose.setContent
import androidx.activity.result.contract.ActivityResultContracts
import androidx.compose.runtime.*

class MainActivity : ComponentActivity() {
    private var service by mutableStateOf<LinkService?>(null)
    private var feedback by mutableStateOf<String?>(null)
    private var epoch by mutableIntStateOf(0)
    private val connection = object : ServiceConnection {
        override fun onServiceConnected(name: ComponentName, binder: IBinder) {
            service = (binder as LinkService.LocalBinder).service
        }
        override fun onServiceDisconnected(name: ComponentName) {
            service = null
        }
    }
    private val permission = registerForActivityResult(ActivityResultContracts.RequestMultiplePermissions()) {
        if (it[Manifest.permission.BLUETOOTH_CONNECT] == false) feedback = "请允许连接附近设备"
        else showDevices()
    }

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        bindService(Intent(this, LinkService::class.java), connection, BIND_AUTO_CREATE)
        setContent {
            val current = service
            val connected = current?.connected == true
            val link = current?.link
            key(epoch, connected) {
                Controls(
                    feedback ?: current?.status ?: "未连接", connected, ::chooseDevice,
                    drive = { vx, vy, turn -> link?.update(DriveInput.frame(vx, vy, turn)) },
                    moveArm = { index, angle -> link?.arm(index, angle) },
                    stop = { all -> link?.stopLineAndMotion(all) },
                    startLine = { link?.startLine() }
                )
            }
        }
    }

    private fun chooseDevice() {
        val permissions = mutableListOf<String>()
        if (Build.VERSION.SDK_INT >= 31) permissions.add(Manifest.permission.BLUETOOTH_CONNECT)
        if (Build.VERSION.SDK_INT >= 33) permissions.add(Manifest.permission.POST_NOTIFICATIONS)
        val missing = permissions.filter { checkSelfPermission(it) != PackageManager.PERMISSION_GRANTED }
        if (missing.isEmpty()) showDevices() else permission.launch(missing.toTypedArray())
    }

    @SuppressLint("MissingPermission")
    private fun showDevices() {
        service?.link?.stopLineAndMotion()
        epoch++
        val adapter = getSystemService(BluetoothManager::class.java)?.adapter
        if (adapter?.isEnabled != true) {
            feedback = "请在系统设置开启蓝牙"
            return
        }
        val paired = adapter.bondedDevices.sortedBy { it.name ?: it.address }
        if (paired.isEmpty()) {
            feedback = "请先在系统蓝牙设置中配对车载模块"
            return
        }
        AlertDialog.Builder(this).setTitle("选择已配对的车载模块")
            .setItems(paired.map { "${it.name ?: "蓝牙设备"}  ${it.address}" }.toTypedArray()) { _, i ->
                feedback = null
                startForegroundService(Intent(this, LinkService::class.java)
                    .putExtra("address", paired[i].address))
            }.apply {
                if (service?.connected == true) {
                    setNeutralButton("断开连接") { _, _ ->
                        startService(Intent(this@MainActivity, LinkService::class.java).setAction("disconnect"))
                    }
                }
            }.setNegativeButton("取消", null).show()
    }

    override fun onPause() {
        service?.link?.stopLineAndMotion()
        epoch++
        super.onPause()
    }

    override fun onDestroy() {
        unbindService(connection)
        super.onDestroy()
    }
}
