package com.mkryuchkov.pose

/**
 * How many times a second something happens, counted over windows of about [windowNs].
 *
 * Counted, not worked out from the gap between two events: events that are queued and handed on
 * in bunches, as moves posted to a busy main thread are, arrive microseconds apart and would read
 * as thousands a second. Reads 0 once nothing has happened for two windows.
 *
 * Plain Kotlin; one writer. Times are nanoseconds on one clock.
 */
class RateMeter(private val windowNs: Long = 1_000_000_000L) {

    private var windowStart = 0L
    private var count = 0
    private var last = 0L

    @Volatile
    private var measured = 0f

    fun tick(ns: Long) {
        if (windowStart == 0L || ns - last > 2 * windowNs) {
            windowStart = ns
            count = 0
        }
        last = ns
        count++
        if (ns - windowStart >= windowNs) {
            measured = (count - 1) * 1e9f / (ns - windowStart)
            windowStart = ns
            count = 1
        }
    }

    /** Events a second as of [nowNs]. */
    fun hz(nowNs: Long): Float = if (last == 0L || nowNs - last > 2 * windowNs) 0f else measured

    fun reset() {
        windowStart = 0L
        count = 0
        last = 0L
        measured = 0f
    }
}
