import { HudIcon } from './HudIcon'
import { useCallback, useEffect, useRef, useState } from 'react'
import {
  getRobotModeWebSocketUrl,
  getTeleoperationStatus,
  startTeleoperation,
  startTeleoperationTracking,
  stopTeleoperation,
} from '../services/api'


// Quest view choices. The headset shows one camera full size, or two side by side
// in the order they were selected (first = left).
const XR_CAMERAS = [
  ['d415', 'D415 head camera', 'RealSense on the head, from ROS2'],
  ['gripper', 'Gripper camera', 'USB camera on the gripper'],
  ['robot', 'R1 built-in camera', "Robot's own head camera (RTSP)"],
]
const XR_CAMERA_NAMES = Object.fromEntries(XR_CAMERAS.map(([id, name]) => [id, name]))

export function TeleoperationPanel({ onGripperCameraUse }) {
  const [status, setStatus] = useState({ running: false, output: [] })
  const [busy, setBusy] = useState(false)
  const [error, setError] = useState('')
  const [notification, setNotification] = useState(null)
  const [mode, setMode] = useState(null)
  const [modeError, setModeError] = useState('')
  const [xrCameras, setXrCameras] = useState(['d415', 'gripper'])
  const mounted = useRef(true)
  const questHost = window.location.hostname
  const questUrl = status.quest_url || `https://${questHost}:8012/?ws=wss://${questHost}:8012`
  const phaseLabels = {
    checking_gripper: 'Checking ST3215 gripper…',
    starting_camera: 'Starting camera server…',
    launching: 'Launching XR teleoperation…',
  }

  const refresh = useCallback(async () => {
    try {
      const result = await getTeleoperationStatus()
      if (mounted.current) {
        setStatus(result)
        if (!result.running) {
          setNotification((current) => current?.type === 'started' ? null : current)
        }
        setError('')
      }
    } catch (requestError) {
      if (mounted.current) setError(requestError.message)
    }
  }, [])

  useEffect(() => {
    mounted.current = true
    void refresh()
    const timer = window.setInterval(refresh, 2000)
    return () => {
      mounted.current = false
      window.clearInterval(timer)
    }
  }, [refresh])

  useEffect(() => {
    let active = true
    let socket = null
    let reconnectTimer = null
    let reconnectDelay = 1000

    const connect = () => {
      socket = new WebSocket(getRobotModeWebSocketUrl())
      socket.onopen = () => {
        reconnectDelay = 1000
        if (active) setModeError('')
      }
      socket.onmessage = (event) => {
        if (!active) return
        try {
          const result = JSON.parse(event.data)
          if (result.error) {
            setModeError(result.error)
          } else {
            setMode(result)
            setModeError('')
          }
        } catch {
          setModeError('The robot mode update could not be decoded.')
        }
      }
      socket.onclose = () => {
        if (!active) return
        setModeError('Robot mode connection lost. Reconnecting…')
        reconnectTimer = window.setTimeout(connect, reconnectDelay)
        reconnectDelay = Math.min(reconnectDelay * 2, 5000)
      }
    }

    connect()
    return () => {
      active = false
      if (reconnectTimer !== null) window.clearTimeout(reconnectTimer)
      if (socket && socket.readyState < WebSocket.CLOSING) socket.close()
    }
  }, [])

  const start = async () => {
    onGripperCameraUse(xrCameras.includes('gripper'))
    setBusy(true)
    setError('')
    try {
      const result = await startTeleoperation('controller', xrCameras)
      setStatus(result)
      setNotification({
        type: 'started',
        message: xrCameras.length
          ? `Session starting: gripper check, camera server (${xrCameras.map((id) => XR_CAMERA_NAMES[id]).join(' | ')}), then XR.`
          : 'Session starting: gripper check, then XR without camera video.',
      })
    } catch (requestError) {
      onGripperCameraUse(false)
      setError(requestError.message)
    } finally {
      setBusy(false)
    }
  }

  const beginTracking = async () => {
    const confirmed = window.confirm(
      'Start robot tracking now? Keep the emergency stop ready. ' +
      'Before pressing X, look straight ahead and align your arms with the robot. Its arms will move toward the controller poses.'
    )
    if (!confirmed) return
    setBusy(true)
    setError('')
    try {
      setStatus(await startTeleoperationTracking())
      setNotification({
        type: 'started',
        message: 'Tracking started in WALK mode. Press X on the Quest to switch to MANIPULATION (arms follow).',
      })
    } catch (requestError) {
      setError(requestError.message)
    } finally {
      setBusy(false)
    }
  }

  const stop = async () => {
    const confirmed = window.confirm(
      'Stop teleoperation and disconnect the Quest 3 session?'
    )
    if (!confirmed) return
    setBusy(true)
    setError('')
    try {
      setStatus(await stopTeleoperation())
      setNotification({
        type: 'stopped',
        message: 'Teleoperation stopping: arms return home and FSM 811 is requested.',
      })
    } catch (requestError) {
      setError(requestError.message)
    } finally {
      setBusy(false)
    }
  }

  const copyQuestUrl = async () => {
    try {
      await navigator.clipboard.writeText(questUrl)
      setNotification({
        type: 'started',
        message: 'Quest 3 address copied to the clipboard.',
      })
    } catch {
      setError('Could not copy the Quest 3 address. Copy it manually below.')
    }
  }

  const launchReady = mode?.fsm_id === 811 && !mode?.stale && !modeError
  const shownCameras = status.running ? (status.config?.xr_cameras || []) : xrCameras
  useEffect(() => {
    if (!busy) onGripperCameraUse(status.running && shownCameras.includes('gripper'))
  }, [busy, status.running, shownCameras, onGripperCameraUse])
  const toggleCamera = (id) => setXrCameras((current) => (
    current.includes(id) ? current.filter((item) => item !== id)
      : current.length < 2 ? [...current, id] : current
  ))

  return (
    <section className="panel teleoperation-panel">
      <div className="teleoperation-heading">
        <div>
          <p className="eyebrow">XR TELEOPERATION</p>
          <h2>Hand and arm control</h2>
        </div>
        <span className={`status-pill ${status.running ? 'live' : ''}`}>
          <i /> {status.stopping
            ? 'Stopping · FSM 811 requested'
            : status.tracking
              ? `Tracking · PID ${status.pid}`
              : phaseLabels[status.phase]
                ? phaseLabels[status.phase]
                : status.running
                  ? `Ready · PID ${status.pid}`
                  : 'Stopped'}
        </span>
      </div>

      <p className="teleoperation-warning">
        Quest 3 · R1_A5 arms + ST3215 grippers (left ID 4, right ID 6) · the cameras chosen
        under Quest view. Each trigger closes the gripper on its side; the gripper
        panel below can also move a gripper until its trigger moves again. Locomotion mode: the robot keeps its balance controller (no debug
        mode). WALK: left stick moves, right stick turns. X toggles MANIPULATION: the robot
        stops and the arms follow the controllers.
        A quits. Holding both sticks pressed for 1 s damps the robot (it goes limp, use
        only when supported). Keep the robot in view and the emergency stop ready.
      </p>

      <div className={`teleoperation-mode ${launchReady ? 'ready' : ''}`}>
        <div>
          <span>ROBOT MODE</span>
          <strong>{mode?.display || 'Waiting for robot mode…'}</strong>
        </div>
        <small>
          {launchReady
            ? 'Ready to launch teleoperation'
            : 'Launch requires locomotion mode 811'}
        </small>
      </div>
      {modeError && <p className="mode-detail teleoperation-mode-error">{modeError}</p>}
      {status.gripper_warning && <p className="mode-detail teleoperation-mode-error" role="status">{status.gripper_warning}</p>}
      {status.camera_warning && <p className="mode-detail teleoperation-mode-error" role="status">{status.camera_warning}</p>}

      {notification && (
        <div className={`teleoperation-notification ${notification.type}`} role="status">
          <div>
            <strong>{notification.type === 'started' ? 'XR session update' : 'Session ended'}</strong>
            <span>{notification.message}</span>
          </div>
          <button type="button" aria-label="Dismiss notification" onClick={() => setNotification(null)}><HudIcon name="close" /></button>
        </div>
      )}

      {status.running && status.phase !== 'checking_gripper' && status.phase !== 'starting_camera' && (
        <div className="quest-access-card">
          <div>
            <span>QUEST 3 ACCESS</span>
            <strong>
              {shownCameras.length
                ? 'Open this address in the Quest browser, accept the certificate, press Enter VR and wait for the camera image.'
                : 'Open this address in the Quest browser, accept the certificate and enter XR. Keep the robot in direct view.'}
            </strong>
          </div>
          <code>{questUrl}</code>
          <button type="button" className="button secondary" onClick={copyQuestUrl}>Copy address</button>
        </div>
      )}

      <fieldset className="xr-camera-picker" disabled={status.running || busy}>
        <legend>
          <span>QUEST VIEW</span>
          <small>
            {status.running
              ? 'Cameras in this session. Stop teleoperation to change them.'
              : 'Select up to two cameras. With two, the first selected is shown on the left.'}
          </small>
        </legend>
        <div className="xr-camera-options">
          <button
            type="button"
            className={`xr-camera-option ${shownCameras.length === 0 ? 'selected' : ''}`}
            aria-pressed={shownCameras.length === 0}
            onClick={() => setXrCameras([])}
          >
            <strong>No camera</strong>
            <small>Control without robot video</small>
          </button>
          {XR_CAMERAS.map(([id, name, detail]) => {
            const position = shownCameras.indexOf(id)
            const selected = position >= 0
            const full = !selected && shownCameras.length >= 2
            return (
              <button
                type="button"
                key={id}
                className={`xr-camera-option ${selected ? 'selected' : ''}`}
                aria-pressed={selected}
                disabled={full}
                title={full ? 'Two cameras are already selected. Deselect one first.' : undefined}
                onClick={() => toggleCamera(id)}
              >
                <b>{selected ? (shownCameras.length === 2 ? (position === 0 ? 'LEFT' : 'RIGHT') : 'FULL') : ''}</b>
                <strong>{name}</strong>
                <small>{detail}</small>
              </button>
            )
          })}
        </div>
      </fieldset>

      <div className="teleoperation-controls">
        <label>
          <span>Input mode</span>
          <select value="controller" disabled>
            <option value="controller">Controller (required for walk/manipulation)</option>
          </select>
        </label>
        <div className="teleoperation-config">
          <span>R1_A5 · {status.config?.end_effector || 'ST3215 grippers'} · {status.config?.network_interface || 'robot interface'}</span>
          <span>{shownCameras.length ? shownCameras.map((id) => XR_CAMERA_NAMES[id]).join(' | ') : 'No robot video'} · Motion on</span>
          {status.config?.head_tracking ? (
            <span>Head tracking in MANIPULATION · Look straight ahead and align your arms with the robot before pressing X.</span>
          ) : status.config?.head_pose && (
            <span>Fixed head pose in MANIPULATION · {status.config.head_pose} rad</span>
          )}
        </div>
        {status.running ? (
          <div className="teleoperation-actions">
            {!status.tracking && !status.stopping && (
              <button className="button primary" disabled={busy || status.phase !== 'ready'} onClick={beginTracking}>Start robot tracking</button>
            )}
            <button className="button danger" disabled={busy || status.stopping} onClick={stop}>Stop teleoperation</button>
          </div>
        ) : (
          <button
            className="button primary"
            disabled={busy || !launchReady}
            onClick={start}
            title={launchReady ? 'Launch teleoperation' : 'Robot must be in locomotion mode 811'}
          >
            Launch teleoperation
          </button>
        )}
      </div>

      {status.output?.length > 0 && (
        <pre className="teleoperation-output">{status.output.join('\n')}</pre>
      )}
      {!status.running && status.error && <p className="error-message">Last session: {status.error}</p>}
      {error && <p className="error-message">{error}</p>}
    </section>
  )
}
