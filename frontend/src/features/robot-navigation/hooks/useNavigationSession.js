import { useCallback, useEffect, useRef, useState } from 'react'
import { getLidarWebSocketUrl } from '../../../shared/api/lidar.js'
import { leaveNavigation, navigationHeartbeat } from '../api.js'

// Live lidar/navigation status and the motion lease. The lease ends, and the
// robot stops, when the page is left or hidden or the live status is lost.
export function useNavigationSession() {
  const [status, setStatus] = useState(null)
  const [online, setOnline] = useState(false)
  const [busy, setBusy] = useState('')
  const [error, setError] = useState('')
  const token = useRef(null)
  const statusAt = useRef(0)
  const mounted = useRef(false)

  const leave = useCallback(() => {
    if (token.current) {
      token.current = null
      void leaveNavigation().catch(() => {})
    }
  }, [])

  useEffect(() => {
    mounted.current = true
    let active = true
    let socket
    let reconnect
    let heartbeatPending = false
    const connect = () => {
      socket = new WebSocket(getLidarWebSocketUrl())
      socket.onmessage = (event) => {
        if (!active) return
        try {
          setStatus(JSON.parse(event.data))
          setOnline(true)
          statusAt.current = performance.now()
        } catch { setError('Could not read navigation status.') }
      }
      socket.onclose = () => {
        if (!active) return
        setOnline(false)
        leave()
        reconnect = window.setTimeout(connect, 1000)
      }
    }
    const hidden = () => { if (document.hidden) leave() }
    connect()
    const heartbeat = window.setInterval(async () => {
      if (!token.current || heartbeatPending) return
      if (performance.now() - statusAt.current > 1500) {
        leave()
        setOnline(false)
        setError('Live status lost. Navigation stopped.')
        return
      }
      heartbeatPending = true
      try { await navigationHeartbeat(token.current) } catch (failure) {
        leave()
        if (active) setError(failure.message)
      } finally { heartbeatPending = false }
    }, 500)
    window.addEventListener('pagehide', leave)
    document.addEventListener('visibilitychange', hidden)
    return () => {
      active = false
      mounted.current = false
      window.clearTimeout(reconnect)
      window.clearInterval(heartbeat)
      window.removeEventListener('pagehide', leave)
      document.removeEventListener('visibilitychange', hidden)
      leave()
      if (socket?.readyState < WebSocket.CLOSING) socket.close()
    }
  }, [leave])

  // A session that ended on the server releases the local lease.
  const running = status?.motion?.running
  useEffect(() => { if (running === false) token.current = null }, [running])

  const run = useCallback(async (name, action) => {
    setBusy(name)
    setError('')
    try {
      const next = await action()
      if (name === 'navigate') {
        if (!mounted.current) void leaveNavigation().catch(() => {})
        else token.current = next.lease_token
      }
      return next
    } catch (failure) { setError(failure.message) } finally { setBusy('') }
    return null
  }, [])

  return { status, online, busy, error, run }
}
