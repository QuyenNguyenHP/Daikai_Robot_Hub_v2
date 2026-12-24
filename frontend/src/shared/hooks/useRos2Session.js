import { useEffect, useRef, useState } from 'react'
import { getRos2WebSocketUrl, gestureControlHeartbeat, leaveGestureControl } from '../api/camera.js'

export function useRos2Session({ cameraOnly }) {
  const [status, setStatus] = useState(null)
  const [online, setOnline] = useState(false)
  const [busy, setBusy] = useState('')
  const [error, setError] = useState('')
  const [external, setExternal] = useState(false)
  const [profile, setProfile] = useState('rgb_depth')
  const token = useRef(null)
  const statusAt = useRef(0)
  const mounted = useRef(false)

  useEffect(() => {
    mounted.current = true
    let active = true
    let socket
    let reconnect
    let heartbeatPending = false
    const connect = () => {
      socket = new WebSocket(getRos2WebSocketUrl())
      socket.onmessage = (event) => {
        if (!active) return
        try {
          const next = JSON.parse(event.data)
          setStatus(next)
          if (next.active) {
            setExternal(next.external_camera)
            setProfile(next.camera_profile || 'rgb_depth')
          }
          setOnline(true)
          statusAt.current = performance.now()
        } catch { setError('Could not read ROS2 status.') }
      }
      socket.onclose = () => {
        if (!active) return
        setOnline(false)
        leave()
        reconnect = window.setTimeout(connect, 1000)
      }
    }
    const leave = () => {
      if (token.current) {
        token.current = null
        void leaveGestureControl().catch(() => {})
      }
    }
    const hidden = () => { if (document.hidden) leave() }
    connect()
    const heartbeat = cameraOnly ? undefined : window.setInterval(async () => {
      if (!token.current || heartbeatPending) return
      if (performance.now() - statusAt.current > 1500) {
        leave()
        setOnline(false)
        setError('Live status lost. Gesture control stopped.')
        return
      }
      heartbeatPending = true
      try { await gestureControlHeartbeat(token.current) }
      catch (failure) {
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
  }, [cameraOnly])

  const run = async (name, action) => {
    setBusy(name)
    setError('')
    try {
      const next = await action()
      if (!mounted.current) {
        if (name === 'motion') void leaveGestureControl().catch(() => {})
        return
      }
      if (name === 'motion') {
        token.current = next.lease_token
        setStatus((current) => ({ ...current, motion: next }))
      } else if (name === 'stop-motion') {
        token.current = null
        setStatus((current) => ({ ...current, motion: next }))
      } else {
        setStatus(next)
      }
    } catch (failure) { setError(failure.message) }
    finally { setBusy('') }
  }
  const motion = status?.motion
  const locked = Boolean(busy) || !online
  return { status, online, error, locked, motion, run, external, setExternal, profile, setProfile }
}
