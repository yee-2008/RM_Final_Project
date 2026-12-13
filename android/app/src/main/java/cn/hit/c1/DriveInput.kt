package cn.hit.c1

import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.hypot
import kotlin.math.roundToInt
import kotlin.math.sign

internal data class Translation(val forward: Int = 0, val left: Int = 0)

internal object DriveInput {
    private const val DEAD_ZONE = 0.16f
    private const val DIAGONAL = 0.70710678f

    private fun strength(distance: Float): Int {
        val travel = (distance - DEAD_ZONE).coerceAtLeast(0f) / (1f - DEAD_ZONE)
        return (travel * 1.30f * 100f).roundToInt().coerceAtMost(100)
    }

    // 屏幕 X 向右、Y 向下。正 vx 向前，正 vy 向左。
    fun translation(x: Float, y: Float): Translation {
        val speed = strength(hypot(x, y))
        if (speed == 0) return Translation()
        val diagonal = (speed * DIAGONAL).roundToInt()
        return when ((atan2(-y, x) / (PI / 4)).roundToInt() and 7) {
            0 -> Translation(0, -speed)
            1 -> Translation(diagonal, -diagonal)
            2 -> Translation(speed, 0)
            3 -> Translation(diagonal, diagonal)
            4 -> Translation(0, speed)
            5 -> Translation(-diagonal, diagonal)
            6 -> Translation(-speed, 0)
            else -> Translation(-diagonal, -diagonal)
        }
    }

    // 右摇杆向左为逆时针。垂直位移不会进入转向指令。
    fun turn(x: Float): Int = -x.sign.toInt() * strength(abs(x))

    fun frame(forward: Int, left: Int, turn: Int): String =
        if (forward == 0 && left == 0 && turn == 0) "S\n" else "J,$forward,$left,$turn\n"
}
