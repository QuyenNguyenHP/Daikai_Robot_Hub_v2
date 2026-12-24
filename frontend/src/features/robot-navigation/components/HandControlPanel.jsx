import { useRos2Session } from '../../../shared/hooks/useRos2Session.js'
import { useEffect, useState } from 'react'
import { enableHandControl, getRos2GestureFeedUrl, stopGestureControl } from '../../../shared/api/camera.js'
import { useRobotMode } from '../../../shared/hooks/useRobotMode.js'

export function HandControlPanel({ movementBlocked = false, onMotionChange, onCameraChange }) {
  const { status, online, error, locked, motion, run } = useRos2Session({ cameraOnly: false })
  const { mode: robotMode } = useRobotMode()
  const [linear, setLinear] = useState(0.4)
  const [turn, setTurn] = useState(0.4)

  useEffect(() => {
    onMotionChange?.(Boolean(status?.motion?.running))
  }, [status?.motion?.running, onMotionChange])

  useEffect(() => { onCameraChange?.(status) }, [status, onCameraChange])

  const gestureAge = status?.gesture?.header?.stamp
    ? Date.now() / 1000 - status.gesture.header.stamp.sec - status.gesture.header.stamp.nanosec / 1e9 : Infinity
  const gestureFresh = online && gestureAge >= 0 && gestureAge <= 0.5

  return (
    <section className="panel ros2-panel">
      <div className="panel-heading">
        <div><p className="eyebrow">GESTURE MOVEMENT</p><h2>Hand Control</h2></div>
        <span className={`status-pill ${online && status?.connected ? 'live' : ''}`}><i />{!online ? 'Offline' : status?.connected ? 'RGB live' : status?.running ? 'Waiting for camera' : 'Stopped'}</span>
      </div>
      {status?.gesture_running && (
        <div className="ros2-gesture-preview">
          <img src={getRos2GestureFeedUrl()} alt="ROS2 hand recognition with landmarks" />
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
      {(error || status?.error || motion?.error) && <p role="alert" className="error-message">{error || status?.error || motion?.error}</p>}
    </section>
  )
}
