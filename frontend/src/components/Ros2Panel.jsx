import { useEffect, useRef, useState } from 'react'
import {
  getRos2WebSocketUrl, getRos2GestureFeedUrl, startRos2Camera, stopRos2Camera,
  enableHandControl, getRobotModeWebSocketUrl,
  stopGestureControl, gestureControlHeartbeat, leaveGestureControl,
} from '../services/api'

export function Ros2Panel({ mode = 'hand', movementBlocked = false, onMotionChange, onCameraChange }) {
  const cameraOnly = mode === 'camera'
  const [robotMode, setRobotMode] = useState(null)
  const [status, setStatus] = useState(null)
  const [online, setOnline] = useState(false)
  const [busy, setBusy] = useState('')
  const [error, setError] = useState('')
  const [external, setExternal] = useState(false)
  const [profile, setProfile] = useState('rgb_depth')
  const [linear, setLinear] = useState(0.4)
  const [turn, setTurn] = useState(0.4)
  const [feedVersion, setFeedVersion] = useState(0)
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
    const heartbeat = window.setInterval(async () => {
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
  }, [])

  useEffect(() => {
    if (cameraOnly) return
    let active = true
    let socket
    let timer
    const connect = () => {
      socket = new WebSocket(getRobotModeWebSocketUrl())
      socket.onmessage = (event) => {
        try { if (active) setRobotMode(JSON.parse(event.data)) } catch { setRobotMode(null) }
      }
      socket.onclose = () => {
        if (active) { setRobotMode(null); timer = window.setTimeout(connect, 1000) }
      }
    }
    connect()
    return () => { active = false; window.clearTimeout(timer); socket?.close() }
  }, [cameraOnly])

  useEffect(() => {
    onMotionChange?.(Boolean(status?.motion?.running))
  }, [status?.motion?.running, onMotionChange])

  useEffect(() => { onCameraChange?.(status) }, [status, onCameraChange])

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
        if (name === 'recognition') setFeedVersion((v) => v + 1)
      }
    } catch (failure) { setError(failure.message) }
    finally { setBusy('') }
  }
  const motion = status?.motion
  const locked = Boolean(busy) || !online
  const gestureAge = status?.gesture?.header?.stamp
    ? Date.now() / 1000 - status.gesture.header.stamp.sec - status.gesture.header.stamp.nanosec / 1e9 : Infinity
  const gestureFresh = online && gestureAge >= 0 && gestureAge <= 0.5

  return (
    <section className="panel ros2-panel">
      <div className="panel-heading">
        <div><p className="eyebrow">{cameraOnly ? 'CAMERA SERVICE' : 'GESTURE MOVEMENT'}</p><h2>{cameraOnly ? 'RealSense · ROS2' : 'Hand Control'}</h2></div>
        <span className={`status-pill ${online && status?.connected ? 'live' : ''}`}><i />{!online ? 'Offline' : status?.connected ? 'RGB live' : status?.running ? 'Waiting for camera' : 'Stopped'}</span>
      </div>
      {cameraOnly && <>
      <p className="mode-detail">One ROS2 camera supplies Console, depth monitoring and Robot Navigation. RGB + Depth offers 15 FPS or 30 FPS over USB 3. Hand Control uses RGB only at 30 FPS, without depth, infrared or point cloud. Stop camera consumers and the camera before changing mode.</p>
      <div className="ros2-controls">
        <label className="ros2-check"><input type="checkbox" checked={external} disabled={locked || status?.active} onChange={(e) => setExternal(e.target.checked)} />Use an existing ROS2 camera publisher</label>
        <label className="ros2-check">Camera mode <select value={profile} disabled={locked || status?.active || external} onChange={(e) => setProfile(e.target.value)}><option value="rgb_depth">RGB + Depth · 15 FPS</option><option value="rgb_depth_30">RGB + Depth · 30 FPS (USB 3)</option><option value="hand_rgb">Hand Control · RGB only · 30 FPS</option></select></label>
        {status?.active
          ? <button className="button secondary" disabled={locked || !status?.can_stop || motion?.running} onClick={() => run('stop-camera', stopRos2Camera)}>Stop ROS2 camera</button>
          : <button className="button primary" disabled={locked || status?.configured === false} onClick={() => run('camera', () => startRos2Camera(external, profile))}>Start ROS2 camera</button>}
      </div>
      {status?.users?.length > 0 && <p className="mode-detail">Camera in use: {status.users.join(', ')}. Stop these consumers before stopping the node.</p>}
      </>}
      {!cameraOnly && <>
      {status?.gesture_running && (
        <div className="ros2-gesture-preview">
          <img src={getRos2GestureFeedUrl(feedVersion)} alt="ROS2 hand recognition with landmarks" />
          <p>{gestureFresh ? status?.gesture?.gesture : 'Waiting for a fresh hand image'} · {motion?.state || 'Recognition only'}</p>
        </div>
      )}
      <div className="ros2-gesture-settings">
        <label>Linear speed (m/s)<input type="number" min="0.01" max="0.5" step="0.01" value={linear} disabled={motion?.running} onChange={(e) => setLinear(Number(e.target.value))} /></label>
        <label>Turn speed (rad/s)<input type="number" min="0.01" max="0.8" step="0.01" value={turn} disabled={motion?.running} onChange={(e) => setTurn(Number(e.target.value))} /></label>
      </div>
      <p className="mode-detail">Open palm → forward · Index finger down or thumb down → backward · Index finger up → turn right · Closed fist or thumb up → stop. The first valid detection sets the direction. Lowering your hand keeps the last direction active while recognition receives fresh images. Hand control does not avoid obstacles.</p>
      <div className="ros2-controls">
        {motion?.running
          ? <button className="button danger" disabled={motion.stop_requested} onClick={() => run('stop-motion', stopGestureControl)}>{motion.stop_requested ? 'Stopping…' : 'Stop gesture control'}</button>
          : <button className="button primary" disabled={locked || movementBlocked || !status?.connected || !status?.gesture_configured || robotMode?.fsm_id !== 811 || robotMode?.stale || robotMode?.control_busy} onClick={() => run('motion', () => enableHandControl({ linear_speed: linear, turn_speed: turn }))}>Hand Control Enable</button>}
        <span className="mode-detail">{motion?.running ? 'Robot control enabled' : 'Control stopped'}</span>
      </div>
      <p className="mode-detail">{movementBlocked ? 'Stop the active navigation session first. ' : ''}Requires live ROS2 camera and FSM 811. Camera controls are in System Services. Keep the remote stop ready.</p>
      <p className="mode-detail">Leaving this page, hiding the tab or losing its heartbeat ends gesture control. Locomotion must be enabled before hardware control.</p>
      </>}
      {(error || status?.error || motion?.error) && <p role="alert" className="error-message">{error || status?.error || motion?.error}</p>}
      {cameraOnly && <details className="ros2-topics"><summary>ROS2 topics · domain {status?.domain_id || '42'}</summary>
        <ul>{Object.entries(status?.topics || {}).map(([name, topic]) => <li key={name}><code>{topic}</code><span>{status?.streams?.[name]?.publishers || 0} publisher(s)</span></li>)}</ul>
        {status?.output?.length > 0 && <pre>{status.output.join('\n')}</pre>}
      </details>}
    </section>
  )
}
