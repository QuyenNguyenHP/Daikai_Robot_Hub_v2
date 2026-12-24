import { CameraSourceSelect } from '../../shared/components/CameraSourceSelect.jsx'
import { HandControlPanel } from './components/HandControlPanel.jsx'
import { useEffect, useState } from 'react'
import { getRobotAutoWalkWebSocketUrl, startRobotAutoWalk, stopRobotAutoWalk } from './api.js'
import { getRobotStereoStreamUrl, getRobotStereoWebSocketUrl, startRobotStereoView, stopRobotStereoView } from '../../shared/api/vision.js'

function Monitor({ title, view, running, streamVersion }) {
  return (
    <section className="panel stereo-monitor-panel">
      <div className="stereo-monitor-heading">
        <h2>{title}</h2>
        <span className={`status-pill ${running ? 'live' : ''}`}><i /> {running ? 'Live' : 'Offline'}</span>
      </div>
      <div className="stereo-monitor">
        {running ? <img src={getRobotStereoStreamUrl(view, streamVersion)} alt={`${title} live monitor`} /> : (
          <div className="camera-placeholder"><div className="camera-icon">⌾</div><strong>{title} is offline</strong><span>Start distance monitor to activate this view</span></div>
        )}
      </div>
    </section>
  )
}

export function RobotNavigationPage() {
  const [stereo, setStereo] = useState(null)
  const [walk, setWalk] = useState(null)
  const [busyAction, setBusyAction] = useState('')
  const [walkBusyAction, setWalkBusyAction] = useState('')
  const [error, setError] = useState('')
  const [streamVersion, setStreamVersion] = useState(0)
  const [cameraStatus, setCameraStatus] = useState(null)
  const [handRunning, setHandRunning] = useState(false)
  const [walkOnline, setWalkOnline] = useState(false)
  const [settingsByMode, setSettingsByMode] = useState(() => {
    const defaults = {
    mode: 'avoid',
    follow_distance_m: 0.6,
    forward_steps: 2,
    max_right_turns: 10,
    clearance_m: 0.5,
    forward_speed_m_s: 0.4,
    turn_speed_rad_s: 1,
    }
    return { avoid: { ...defaults }, follow_marker: { ...defaults, mode: 'follow_marker' } }
  })

  useEffect(() => {
    let active = true
    let socket
    let reconnectTimer
    const connect = () => {
      socket = new WebSocket(getRobotStereoWebSocketUrl())
      socket.onmessage = (event) => {
        if (active) setStereo(JSON.parse(event.data))
      }
      socket.onclose = () => {
        if (active) reconnectTimer = window.setTimeout(connect, 1000)
      }
    }
    connect()
    let walkSocket
    let walkReconnectTimer
    const connectWalk = () => {
      walkSocket = new WebSocket(getRobotAutoWalkWebSocketUrl())
      walkSocket.onmessage = (event) => {
        if (!active) return
        try {
          setWalk(JSON.parse(event.data))
          setWalkOnline(true)
        } catch {
          setError('Autonomous walk status could not be decoded.')
        }
      }
      walkSocket.onclose = () => {
        if (active) { setWalkOnline(false); walkReconnectTimer = window.setTimeout(connectWalk, 1000) }
      }
    }
    connectWalk()
    return () => {
      active = false
      window.clearTimeout(reconnectTimer)
      window.clearTimeout(walkReconnectTimer)
      if (socket?.readyState < WebSocket.CLOSING) socket.close()
      if (walkSocket?.readyState < WebSocket.CLOSING) walkSocket.close()
    }
  }, [])

  const updateSetting = (mode, name) => (event) => setSettingsByMode((current) => ({ ...current, [mode]: { ...current[mode], [name]: Number(event.target.value) } }))

  const startWalk = async (mode) => {
    setWalkBusyAction(mode)
    setError('')
    try {
      setWalk(await startRobotAutoWalk(settingsByMode[mode]))
    } catch (requestError) {
      setError(requestError.message)
    } finally {
      setWalkBusyAction('')
    }
  }

  const stopWalk = async () => {
    setWalkBusyAction('stop-walk')
    setError('')
    try {
      setWalk(await stopRobotAutoWalk())
    } catch (requestError) {
      setError(requestError.message)
    } finally {
      setWalkBusyAction('')
    }
  }

  const startDistance = async () => {
    setBusyAction('start-distance')
    setError('')
    try {
      setStereo(await startRobotStereoView('depth'))
      setStreamVersion((version) => version + 1)
    } catch (requestError) {
      setError(requestError.message)
    } finally {
      setBusyAction('')
    }
  }

  const stopDistance = async () => {
    setBusyAction('stop-distance')
    setError('')
    try {
      setStereo(await stopRobotStereoView('depth'))
    } catch (requestError) {
      setError(requestError.message)
    } finally {
      setBusyAction('')
    }
  }

  const running = Boolean(walk?.running)
  const event = walk?.event
  const depthUnavailable = stereo?.camera_source === 'd415' && cameraStatus?.depth_enabled === false
  const activeMode = walk?.settings?.mode
  const modeCards = [
    { id: 'avoid', number: '01', title: 'Obstacle avoidance', description: 'Move forward while checking depth. Turn right when the travel corridor is blocked.', action: 'Start obstacle avoidance' },
    { id: 'follow_marker', number: '02', title: 'Marker following', description: 'Follow ArUco marker ID 0 and hold the selected distance. Stop when the marker is lost.', action: 'Start marker following' },
  ]
  const commonFields = [
    ['clearance_m', 'Obstacle clearance', 0.3, 5, 0.1, 'm'],
    ['forward_speed_m_s', 'Forward speed', 0.01, 0.5, 0.01, 'm/s'],
    ['turn_speed_rad_s', 'Turn speed', 0.01, 1, 0.01, 'rad/s'],
  ]

  return (
    <div className="object-distance-page navigation-page">
      <header className="navigation-heading">
        <div><p className="eyebrow">MOVEMENT MODES</p><h1>Robot Navigation</h1><p>Choose how the robot moves. Only one movement mode can run at a time.</p></div>
        <span className={`status-pill ${running || handRunning ? 'live' : ''}`}><i />{handRunning ? 'Hand control active' : running ? activeMode === 'follow_marker' ? 'Following marker' : 'Avoiding obstacles' : 'No active movement'}</span>
      </header>

      {(error || walk?.error || stereo?.error) && <p role="alert" className="error-message stereo-page-error">{error || walk?.error || stereo?.error}</p>}

      {depthUnavailable && <p className="mode-detail">RGB-only mode is selected. Obstacle avoidance and marker following require RGB + Depth. Select RGB + Depth in System Services.</p>}
      <div className="navigation-mode-grid">
        {modeCards.map((card) => {
          const active = running && activeMode === card.id
          const ownsEvent = activeMode === card.id
          const settings = settingsByMode[card.id]
          const fields = card.id === 'avoid'
            ? [['forward_steps', 'Forward command time', 1, 100, 1, 's'], ['max_right_turns', 'Maximum turning time', 1, 20, 1, 's'], ...commonFields]
            : [['follow_distance_m', 'Follow distance', 0.6, 3, 0.1, 'm'], ...commonFields]
          return (
            <section className={`panel navigation-mode-card ${active ? 'is-active' : ''}`} key={card.id} aria-labelledby={`heading-${card.id}`}>
              <div className="navigation-card-heading"><span className="navigation-mode-number">{card.number}</span><span className={`status-pill ${active ? 'live' : ''}`}><i />{active ? walk?.stop_requested ? 'Stopping…' : 'Running' : running || handRunning ? 'Another mode active' : 'Ready'}</span></div>
              <h2 id={`heading-${card.id}`}>{card.title}</h2>
              <p className="navigation-description">{card.description}</p>
              <div className="auto-walk-settings navigation-settings">
                {fields.map(([name, label, min, max, step, unit]) => <label key={name}><span>{label}</span><div><input type="number" value={settings[name]} min={min} max={max} step={step} disabled={running || handRunning || Boolean(walkBusyAction)} onChange={updateSetting(card.id, name)} /><small>{unit}</small></div></label>)}
              </div>
              <p className="navigation-mode-note">{card.id === 'avoid' ? 'The forward limit counts command time in seconds, not footsteps or measured distance. Turning and waiting do not count.' : 'Marker: ArUco DICT_4X4_50 · ID 0. Any printed side length is supported; distance is measured from camera depth, so no size entry is needed. Keep the marker large enough in view for reliable detection and depth.'}</p>
              {ownsEvent && event && <div className="auto-walk-status" aria-live="polite"><div className={`auto-walk-event ${event.type}`}><strong>{!running ? 'Last session: ' : ''}{event.message}</strong>{event.distance_m != null && <span>Clearance: {event.distance_m.toFixed(2)} m</span>}{event.completed_steps != null && <span>{event.completed_steps}/{event.target_steps} s forward · {event.completed_turns} s turning</span>}{event.marker_distance_m != null && <span>Marker: {event.marker_distance_m.toFixed(2)} m · target: {event.target_distance_m?.toFixed(2)} m</span>}</div></div>}
              <div className="navigation-card-action">
                {active
                  ? <button type="button" className="button danger" disabled={walkBusyAction === 'stop-walk' || walk?.stop_requested} onClick={stopWalk}>{walkBusyAction === 'stop-walk' || walk?.stop_requested ? 'Stopping…' : 'Stop movement'}</button>
                  : <button type="button" className="button primary" disabled={depthUnavailable || !walkOnline || running || handRunning || Boolean(busyAction) || Boolean(walkBusyAction) || walk?.configured === false} onClick={() => startWalk(card.id)}>{walkBusyAction === card.id ? 'Starting…' : card.action}</button>}
              </div>
            </section>
          )
        })}
      </div>

      <section className="panel navigation-perception" aria-labelledby="navigation-perception-title">
        <div className="navigation-perception-heading">
          <div><p className="eyebrow">SHARED CAMERA</p><h2 id="navigation-perception-title">Depth & travel corridor</h2><p>Shared by obstacle avoidance and marker following. Enable the ROS2 camera in System Services.</p></div>
          <div className="ros2-controls">
            <CameraSourceSelect status={stereo} disabled={running || handRunning || Boolean(busyAction) || Boolean(walkBusyAction)} onStatus={setStereo} onError={setError} />
            {stereo?.views?.depth
              ? <button type="button" className="button secondary" disabled={Boolean(busyAction)} onClick={stopDistance}>{busyAction === 'stop-distance' ? 'Stopping…' : 'Hide depth monitor'}</button>
              : <button type="button" className="button secondary" disabled={depthUnavailable || Boolean(busyAction)} onClick={startDistance}>{busyAction === 'start-distance' ? 'Starting…' : 'Show depth monitor'}</button>}
          </div>
        </div>
        <div className="navigation-clearance"><strong>{stereo?.obstacle_distance_m == null ? 'No reliable depth' : `${stereo.obstacle_distance_m.toFixed(2)} m clearance`}</strong><span>Center corridor · {stereo?.fps ?? 0} FPS · {stereo?.camera_source === 'd415' ? 'RealSense ROS2' : 'Robot stereo'}</span></div>
        {stereo?.views?.depth && <div className="distance-camera-grid">
          <Monitor title={stereo?.camera_source === 'd415' ? 'D415 camera' : 'Left camera'} view="left" running={busyAction !== 'stop-distance' && Boolean(stereo?.views?.left)} streamVersion={streamVersion} />
          <Monitor title="Metric depth heatmap" view="depth" running={busyAction !== 'stop-distance' && Boolean(stereo?.views?.depth)} streamVersion={streamVersion} />
        </div>}
        <p className="navigation-mode-note">Depth monitoring alone does not move the robot. Hiding the monitor keeps depth available to a running movement session.</p>
      </section>

      <section className="navigation-hand-section" aria-label="03 Hand gesture control"><p className="eyebrow navigation-hand-label">03 · HAND GESTURE CONTROL</p><HandControlPanel movementBlocked={running || Boolean(walkBusyAction)} onMotionChange={setHandRunning} onCameraChange={setCameraStatus} /></section>
      <p className="stereo-safety-note">Depth is a perception estimate, not a safety-rated collision sensor. Hand Control does not avoid obstacles. Keep the remote stop ready.</p>
    </div>
  )
}
