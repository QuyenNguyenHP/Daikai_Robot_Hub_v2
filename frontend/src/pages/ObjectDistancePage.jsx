import { CameraSourceSelect } from '../components/CameraSourceSelect'
import { useEffect, useState } from 'react'
import {
  getRobotAutoWalkWebSocketUrl,
  getRobotStereoStreamUrl,
  getRobotStereoWebSocketUrl,
  startRobotAutoWalk,
  startRobotStereoView,
  stopRobotAutoWalk,
  stopRobotStereoView,
} from '../services/api'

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

export function ObjectDistancePage() {
  const [stereo, setStereo] = useState(null)
  const [walk, setWalk] = useState(null)
  const [busyAction, setBusyAction] = useState('')
  const [walkBusyAction, setWalkBusyAction] = useState('')
  const [error, setError] = useState('')
  const [streamVersion, setStreamVersion] = useState(0)
  const [settings, setSettings] = useState({
    mode: 'avoid',
    follow_distance_m: 0.6,
    forward_steps: 2,
    max_right_turns: 10,
    clearance_m: 0.5,
    forward_speed_m_s: 0.4,
    turn_speed_rad_s: 1,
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
        } catch {
          setError('Autonomous walk status could not be decoded.')
        }
      }
      walkSocket.onclose = () => {
        if (active) walkReconnectTimer = window.setTimeout(connectWalk, 1000)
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

  const updateSetting = (name) => (event) => setSettings((current) => ({ ...current, [name]: Number(event.target.value) }))

  const startWalk = async () => {
    setWalkBusyAction('start-walk')
    setError('')
    try {
      setWalk(await startRobotAutoWalk(settings))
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
  const fields = [
    ['forward_steps', 'Forward travel time', 1, 100, 1, 's'],
    ['max_right_turns', 'Maximum turning time', 1, 20, 1, 's'],
    ['clearance_m', 'Obstacle clearance', 0.3, 5, 0.1, 'm'],
    ['forward_speed_m_s', 'Forward speed', 0.01, 0.5, 0.01, 'm/s'],
    ['turn_speed_rad_s', 'Turn speed', 0.01, 1, 0.01, 'rad/s'],
  ].filter(([name]) => settings.mode !== 'follow_marker' || !['forward_steps', 'max_right_turns'].includes(name))
  if (settings.mode === 'follow_marker') fields.unshift(['follow_distance_m', 'Follow distance', 0.6, 3, 0.1, 'm'])

  return (
    <div className="object-distance-page">
      <section className="stereo-page-heading">
        <div><h1>Autonomous Walk</h1><p>The selected camera measures depth to check the center travel corridor.</p></div>
        <div className="stereo-page-actions">
          <CameraSourceSelect status={stereo} disabled={running || Boolean(busyAction) || Boolean(walkBusyAction)}
            onStatus={setStereo} onError={setError} />
          <span className={`status-pill ${stereo?.views?.depth ? 'live' : ''}`}><i /> {stereo?.views?.depth ? 'Distance live' : 'Distance off'}</span>
          {stereo?.views?.depth
            ? <button type="button" className="button secondary" disabled={Boolean(busyAction)} onClick={stopDistance}>{busyAction === 'stop-distance' ? 'Stopping…' : 'Stop distance monitor'}</button>
            : <button type="button" className="button primary" disabled={Boolean(busyAction)} onClick={startDistance}>{busyAction === 'start-distance' ? 'Starting…' : 'Start distance monitor'}</button>}
        </div>
      </section>

      {(error || walk?.error || stereo?.error) && <p className="error-message stereo-page-error">{error || walk?.error || stereo?.error}</p>}

      <section className="panel auto-walk-panel">
        <div className="auto-walk-heading">
          <div><p className="eyebrow">ROUTE SETTINGS</p><h2>{settings.mode === 'follow_marker' ? 'Follow the marker' : 'Walk and avoid obstacles'}</h2></div>
          <div className="auto-walk-actions">
            {running
              ? <button type="button" className="button danger" disabled={walkBusyAction === 'stop-walk' || walk?.stop_requested} onClick={stopWalk}>{walkBusyAction === 'stop-walk' || walk?.stop_requested ? 'Stopping…' : 'Stop walking'}</button>
              : <button type="button" className="button primary" disabled={Boolean(busyAction) || Boolean(walkBusyAction) || walk?.configured === false} onClick={startWalk}>{walkBusyAction === 'start-walk' ? 'Starting…' : settings.mode === 'follow_marker' ? 'Start following marker' : 'Start autonomous walk'}</button>}
          </div>
        </div>
        <div className="auto-walk-actions marker-mode-select" role="group" aria-label="Walking mode">
          <button type="button" className={`button ${settings.mode === 'avoid' ? 'primary' : 'secondary'}`} disabled={running || Boolean(walkBusyAction)} onClick={() => setSettings((current) => ({ ...current, mode: 'avoid' }))}>Avoid obstacles</button>
          <button type="button" className={`button ${settings.mode === 'follow_marker' ? 'primary' : 'secondary'}`} disabled={running || Boolean(walkBusyAction)} onClick={() => setSettings((current) => ({ ...current, mode: 'follow_marker' }))}>Follow the marker</button>
        </div>
        {settings.mode === 'follow_marker' && <p className="marker-help">ArUco DICT_4X4_50 · ID 0 · printed edge 120 mm. Face the marker toward the selected camera. The robot follows at the chosen distance, waits when the marker is lost, and blocks forward motion when the corridor is obstructed.</p>}
        <div className="auto-walk-settings">
          {fields.map(([name, label, min, max, step, unit]) => <label key={name}><span>{label}</span><div><input type="number" value={settings[name]} min={min} max={max} step={step} disabled={running || Boolean(busyAction) || Boolean(walkBusyAction)} onChange={updateSetting(name)} /><small>{unit}</small></div></label>)}
        </div>
        <div className="auto-walk-status"><div className={`auto-walk-event ${event?.type || ''}`}><strong>{!walk?.running && event?.type === 'blocked' ? 'Previous run: ' : ''}{event?.message || 'Ready to start.'}</strong>{event?.marker_distance_m != null && <><span>Marker ID 0: {event.marker_distance_m.toFixed(2)} m · target {event.target_distance_m?.toFixed(2)} m · bearing {(event.bearing_rad * 180 / Math.PI).toFixed(1)}°</span><span>Forward command: {event.commanded_forward_m_s?.toFixed(2)} m/s · corridor: {event.clearance_m == null ? 'unreliable' : `${event.clearance_m.toFixed(2)} m`}</span></>}{event?.distance_m != null && <span>Measured clearance: {event.distance_m.toFixed(2)} m</span>}{event?.completed_steps != null && <span>{event.completed_steps}/{event.target_steps} s forward · {event.completed_turns} s turning</span>}</div></div>
        {walk?.events?.some((item) => ['step'].includes(item.type)) && <div className="auto-walk-history">{walk.events.filter((item) => ['step'].includes(item.type)).map((item, index) => <div className={item.type} key={`${item.type}-${index}`}><strong>{item.type === 'step' ? 'Forward' : 'Turn right'}</strong><span>{item.message} Clearance {item.distance_m.toFixed(2)} m.</span></div>)}</div>}
      </section>

      <div className="distance-camera-grid">
        <Monitor title={stereo?.camera_source === 'd415' ? 'D415 camera' : 'Left camera'} view="left" running={busyAction !== 'stop-distance' && Boolean(stereo?.views?.left)} streamVersion={streamVersion} />
        <Monitor title="Metric depth heatmap" view="depth" running={busyAction !== 'stop-distance' && Boolean(stereo?.views?.depth)} streamVersion={streamVersion} />
      </div>
      <section className="panel stereo-metrics-panel center-corridor-panel"><p className="eyebrow">CENTER TRAVEL CORRIDOR</p><h2>{stereo?.obstacle_distance_m == null ? 'No reliable depth' : `${stereo.obstacle_distance_m.toFixed(2)} m clearance`}</h2><p>The highlighted center rectangle is the only image region used to decide whether the robot moves forward or turns right.</p><div className="stereo-metrics"><div><strong>{stereo?.fps ?? '—'}</strong><span>FPS</span></div><div><strong>{stereo?.stereo_ms ?? '—'}</strong><span>Stereo ms</span></div><div><strong>{stereo?.camera_source === 'd415' ? 'D415' : 'Robot stereo'}</strong><span>Depth source</span></div><div><strong>{stereo?.pair_delta_ms ?? '—'}</strong><span>Pair delta ms</span></div></div></section>
      <p className="stereo-safety-note">Stereo depth is a perception estimate, not a safety-rated collision sensor. Keep the emergency stop ready.</p>
    </div>
  )
}
