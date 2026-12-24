import { useMapImage } from './hooks/useMapImage.js'
import { LidarCanvas } from './components/LidarCanvas.jsx'
import { useCallback, useEffect, useRef, useState } from 'react'
import { getLidarWebSocketUrl, startLidar, stopLidar, setLidarMode, saveLidarMap, setLidarGate, setLidarInitialPose, autoLocalizeLidar, startNavigation, navigationHeartbeat, stopNavigation, leaveNavigation } from './api.js'
import { useRobotMode } from '../../shared/hooks/useRobotMode.js'
import { MapEditor } from './components/MapEditor.jsx'

const DIRECTION_LABELS = { front: 'Front', rear: 'Rear', left: 'Left', right: 'Right' }
const GATE_FIELDS = [
  ['front_stop_m', 'Front stop (m)', 0.2, 3, 0.05],
  ['rear_stop_m', 'Rear stop (m)', 0.1, 3, 0.05],
  ['side_stop_m', 'Side stop (m)', 0.1, 2, 0.05],
  ['margin_m', 'Corridor margin (m)', 0, 0.5, 0.01],
  ['footprint_front_m', 'Body front (m)', 0.05, 1, 0.01],
  ['footprint_rear_m', 'Body rear (m)', 0.05, 1, 0.01],
  ['footprint_half_width_m', 'Body half width (m)', 0.05, 1, 0.01],
  ['min_points', 'Min points', 1, 50, 1],
]

export function LidarSlamPage() {
  const [status, setStatus] = useState(null)
  const [online, setOnline] = useState(false)
  const { mode: robotMode } = useRobotMode()
  const [busy, setBusy] = useState('')
  const [error, setError] = useState('')
  const mapImage = useMapImage(status?.map?.version)
  const [selectedMap, setSelectedMap] = useState('')
  const [mapName, setMapName] = useState('')
  const [tool, setTool] = useState(null)
  const [pendingGoal, setPendingGoal] = useState(null)
  const [gateDraft, setGateDraft] = useState(null)
  const [speeds, setSpeeds] = useState({ max_linear: 0.4, max_turn: 0.9 })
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
        } catch { setError('Could not read lidar status.') }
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
  const motion = status?.motion
  useEffect(() => { if (motion && !motion.running) token.current = null }, [motion?.running])

  useEffect(() => {
    if (!selectedMap && status?.maps?.length) setSelectedMap(status.map_name || status.maps[status.maps.length - 1])
  }, [status?.maps, status?.map_name, selectedMap])

  const run = async (name, action) => {
    setBusy(name)
    setError('')
    try {
      const next = await action()
      if (!mounted.current) {
        if (name === 'navigate') void leaveNavigation().catch(() => {})
        return next
      }
      if (name === 'navigate') {
        token.current = next.lease_token
        setPendingGoal(null)
      }
      return next
    } catch (failure) { setError(failure.message) } finally { setBusy('') }
    return null
  }

  const pick = (selection) => {
    setTool(null)
    if (selection.kind === 'pose') {
      void run('pose', () => setLidarInitialPose({ x: selection.x, y: selection.y, yaw: selection.yaw }))
    } else {
      setPendingGoal(selection)
    }
  }

  const gate = status?.gate
  const settings = gateDraft || gate?.settings
  const running = Boolean(status?.running)
  const mode = status?.mode || 'off'
  const locked = Boolean(busy) || !online
  const fsm = robotMode?.fsm_id
  const locomotion = fsm === 811 || fsm === 816
  const nav = status?.navigation
  const localization = status?.localization
  const localizing = localization?.state === 'waiting' || localization?.state === 'running'
  const scanFresh = Boolean(gate?.fresh)

  return (
    <div className="lidar-page">
      <section className="panel lidar-view-panel">
        <div className="panel-heading">
          <div><p className="eyebrow">RPLIDAR A2M12 · ROS2</p><h2>{mode === 'off' ? 'Live scan (robot frame)' : mode === 'mapping' ? 'SLAM mapping' : `Navigation · ${status?.map_name || ''}`}</h2></div>
          <span className={`status-pill ${scanFresh ? 'live' : ''}`}><i />{!online ? 'Offline' : scanFresh ? `Scan ${status?.scan?.hz || ''} Hz` : running ? 'Waiting for scan' : 'Stopped'}</span>
        </div>
        <LidarCanvas status={status} mapImage={mapImage} tool={tool} pendingGoal={pendingGoal} onPick={pick} />
        <p className="mode-detail">
          {mode === 'off' && 'Robot frame: forward is up. Red points are the newest scan; coloured boxes are the safety corridors. Check the mounting: an object placed in front of the robot must appear above the blue footprint.'}
          {mode === 'mapping' && 'Walk the robot slowly (Console or remote) around the area. Avoid fast turns; scan matching has no wheel odometry. Save the map when the walls look complete.'}
          {mode === 'navigation' && 'Blue arrow: robot pose. Green: planned path. Orange: keep-out zones. The robot localizes itself once when the map loads. If the red scan still does not line up with the walls, press "Auto localize" (or "Set initial pose" by hand), then pick a goal.'}
        </p>
      </section>

      <div className="lidar-side">
        <section className="panel lidar-panel">
          <div className="panel-heading"><div><p className="eyebrow">SENSOR</p><h2>Lidar service</h2></div></div>
          <dl className="lidar-facts">
            <dt>Serial</dt><dd title={status?.serial_port}>{status?.serial_present ? 'Connected' : 'Not found'}</dd>
            <dt>Scan age</dt><dd>{status?.scan?.age_s != null ? `${Math.round(status.scan.age_s * 1000)} ms` : '—'}</dd>
            <dt>Points</dt><dd>{status?.scan?.raw_points ?? '—'}{status?.scan?.self_points ? ` (${status.scan.self_points} on robot, removed)` : ''}</dd>
            <dt>Mount</dt><dd>z {status?.mount?.z} m · yaw {status?.mount?.yaw} rad</dd>
          </dl>
          <div className="ros2-controls">
            {running || status?.processes?.driver || status?.processes?.worker
              ? <button className="button secondary" disabled={locked || motion?.running} onClick={() => run('stop', stopLidar)}>Stop lidar</button>
              : <button className="button primary" disabled={locked || !status?.configured} onClick={() => run('start', startLidar)}>Start lidar</button>}
          </div>
          {status?.configuration_error && <p className="error-message">{status.configuration_error}</p>}
        </section>

        <section className="panel lidar-panel">
          <div className="panel-heading"><div><p className="eyebrow">SLAM</p><h2>Map</h2></div><span className="status-pill">{mode}</span></div>
          <div className="ros2-controls">
            <button className="button secondary" disabled={locked || !running || mode === 'mapping' || motion?.running} onClick={() => run('mapping', () => setLidarMode('mapping'))}>Start mapping</button>
            <button className="button secondary" disabled={locked || !running || mode === 'off' || motion?.running} onClick={() => run('off', () => setLidarMode('off'))}>Stop SLAM</button>
          </div>
          <div className="lidar-row">
            <input className="lidar-input" placeholder="map name" value={mapName} maxLength={40} onChange={(e) => setMapName(e.target.value.replace(/[^A-Za-z0-9_-]/g, ''))} />
            <button className="button primary" disabled={locked || mode !== 'mapping' || !mapName} onClick={() => run('save', () => saveLidarMap(mapName))}>Save map</button>
          </div>
          <div className="lidar-row">
            <select className="lidar-input" value={selectedMap} onChange={(e) => setSelectedMap(e.target.value)} disabled={!status?.maps?.length}>
              {!status?.maps?.length && <option value="">No saved maps</option>}
              {(status?.maps || []).map((name) => <option key={name} value={name}>{name}</option>)}
            </select>
            <button className="button primary" disabled={locked || !running || !selectedMap || motion?.running} onClick={() => run('navigation', () => setLidarMode('navigation', selectedMap))}>Navigate on map</button>
          </div>
          <p className="mode-detail">Navigation starts at the map origin, which is where mapping began. Start the robot there or set the initial pose on the map.</p>
        </section>

        <section className="panel lidar-panel">
          <div className="panel-heading">
            <div><p className="eyebrow">AUTONOMOUS MOTION ONLY</p><h2>Lidar safety gate</h2></div>
            <span className={`status-pill ${gate?.armed && gate?.enabled ? 'live' : ''}`}><i />{!gate?.armed ? 'Not armed' : gate?.enabled ? 'Armed' : 'Disabled'}</span>
          </div>
          <div className="lidar-directions">
            {Object.entries(DIRECTION_LABELS).map(([key, label]) => {
              const d = gate?.directions?.[key]
              return (
                <div key={key} className={`lidar-direction ${!gate?.fresh ? 'stale' : d?.blocked ? 'blocked' : 'clear'}`}>
                  <span>{label}</span>
                  <strong>{!gate?.fresh ? 'NO DATA' : d?.blocked ? 'BLOCKED' : 'CLEAR'}</strong>
                  <small>{d?.nearest_m != null ? `${d.nearest_m.toFixed(2)} m` : '—'}</small>
                </div>
              )
            })}
          </div>
          <p className="mode-detail">While the lidar runs, Auto Walk, Hand Control and Navigation cannot move into a blocked corridor, and stop when the scan is older than {settings?.max_age_s ?? 0.35} s. While navigating on a map, they also cannot move into its keep-out zones{status?.zones?.length ? ` (${status.zones.length} active)` : ''}. Turning stays allowed. Console and Teleoperation are not limited. The lidar sees only at head height: low objects are not detected.</p>
          {gate?.last?.blocked?.length > 0 && gate.last.age_s < 2 && <p className="error-message">Autonomous command limited: {gate.last.blocked.join(', ')}</p>}
          {settings && (
            <details className="lidar-settings">
              <summary>Gate settings</summary>
              <label className="ros2-check"><input type="checkbox" checked={settings.enabled} onChange={(e) => setGateDraft({ ...settings, enabled: e.target.checked })} />Gate enabled</label>
              <div className="ros2-gesture-settings">
                {GATE_FIELDS.map(([key, label, min, max, step]) => (
                  <label key={key}>{label}<input type="number" min={min} max={max} step={step} value={settings[key]} onChange={(e) => setGateDraft({ ...settings, [key]: Number(e.target.value) })} /></label>
                ))}
              </div>
              <div className="ros2-controls">
                <button className="button primary" disabled={locked || !gateDraft} onClick={async () => {
                  const { max_age_s: _age, ...values } = gateDraft
                  if (await run('gate', () => setLidarGate(values))) setGateDraft(null)
                }}>Apply</button>
                <button className="button secondary" disabled={!gateDraft} onClick={() => setGateDraft(null)}>Discard</button>
              </div>
            </details>
          )}
        </section>

        <section className="panel lidar-panel">
          <div className="panel-heading">
            <div><p className="eyebrow">MOVE_BASE</p><h2>Auto navigation</h2></div>
            <span className={`status-pill ${motion?.running ? 'live' : ''}`}><i />{motion?.running ? 'Driving' : nav?.state || 'Idle'}</span>
          </div>
          <div className="ros2-controls">
            <button className="button primary" disabled={locked || mode !== 'navigation' || motion?.running || !scanFresh || localizing} onClick={() => run('localize', autoLocalizeLidar)}>{busy === 'localize' || localizing ? 'Localizing…' : 'Auto localize'}</button>
            <button className={`button secondary ${tool === 'pose' ? 'active' : ''}`} disabled={mode !== 'navigation' || motion?.running} onClick={() => setTool(tool === 'pose' ? null : 'pose')}>Set initial pose</button>
            <button className={`button secondary ${tool === 'goal' ? 'active' : ''}`} disabled={mode !== 'navigation' || motion?.running || localizing} onClick={() => setTool(tool === 'goal' ? null : 'goal')}>Pick goal</button>
          </div>
          {tool && <p className="mode-detail">Click on the map; drag to set the heading.</p>}
          {localization?.state === 'waiting' && <p className="mode-detail">Map loaded: localizing automatically once Nav2 reports a pose…</p>}
          {localization?.state === 'running' && <p className="mode-detail">Matching the scan to the map…</p>}
          {localization?.state === 'failed' && <p className="error-message">{localization.auto ? 'Automatic localization' : 'Auto localize'} did not set a pose: {localization.reason}</p>}
          {localization?.state === 'ok' && <p className="mode-detail">{localization.auto ? 'Localized automatically' : 'Localized'} at x {localization.x.toFixed(2)} m, y {localization.y.toFixed(2)} m, heading {(localization.yaw * 180 / Math.PI).toFixed(0)}° · {Math.round(localization.inliers * 100)}% of scan points on walls (mean {(localization.mean_m * 100).toFixed(1)} cm). Check that the red scan lines up with the walls.</p>}
          <div className="ros2-gesture-settings">
            <label>Max speed (m/s)<input type="number" min="0.05" max="0.5" step="0.05" value={speeds.max_linear} disabled={motion?.running} onChange={(e) => setSpeeds({ ...speeds, max_linear: Number(e.target.value) })} /></label>
            <label>Max turn (rad/s)<input type="number" min="0.1" max="1.0" step="0.05" value={speeds.max_turn} disabled={motion?.running} onChange={(e) => setSpeeds({ ...speeds, max_turn: Number(e.target.value) })} /></label>
          </div>
          {pendingGoal && <p className="mode-detail">Goal: x {pendingGoal.x.toFixed(2)} m, y {pendingGoal.y.toFixed(2)} m, heading {(pendingGoal.yaw * 180 / Math.PI).toFixed(0)}°</p>}
          <div className="ros2-controls">
            {motion?.running
              ? <button className="button danger" disabled={motion.stop_requested} onClick={() => run('stop-nav', stopNavigation)}>{motion.stop_requested ? 'Stopping…' : 'Stop navigation'}</button>
              : <button className="button primary" disabled={locked || !pendingGoal || mode !== 'navigation' || !locomotion || robotMode?.stale || robotMode?.control_busy || !scanFresh}
                  onClick={() => run('navigate', () => startNavigation({ x: pendingGoal.x, y: pendingGoal.y, yaw: pendingGoal.yaw, ...speeds }))}>Go to goal</button>}
          </div>
          <p className="mode-detail">{motion?.state || 'Stopped'}{motion?.velocity && motion.running ? ` · vx ${motion.velocity[0].toFixed(2)} m/s, wz ${motion.velocity[2].toFixed(2)} rad/s` : ''}</p>
          <p className="mode-detail">Requires FSM 811/816 (now {fsm ?? '—'}), a fresh scan and the gate enabled. Leaving or hiding this page stops the robot. Keep the remote stop ready.</p>
          {motion?.error && <p className="error-message">{motion.error}</p>}
        </section>

        {(error || status?.error) && <p role="alert" className="error-message">{error || status?.error}</p>}
        <details className="ros2-topics"><summary>Lidar ROS2 log</summary>
          {status?.output?.length > 0 ? <pre>{status.output.join('\n')}</pre> : <p className="mode-detail">No output yet.</p>}
        </details>
      </div>

      <MapEditor maps={status?.maps} activeMap={mode === 'navigation' ? status?.map_name : null}
        initialMap={status?.map_name || selectedMap} disabled={!online} />
    </div>
  )
}

export default LidarSlamPage
