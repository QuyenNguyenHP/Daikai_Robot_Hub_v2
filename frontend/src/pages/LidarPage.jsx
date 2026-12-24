import { useCallback, useEffect, useRef, useState } from 'react'
import {
  getLidarWebSocketUrl, getLidarMapUrl, getRobotModeWebSocketUrl,
  startLidar, stopLidar, setLidarMode, saveLidarMap, setLidarGate, setLidarInitialPose, autoLocalizeLidar,
  startNavigation, navigationHeartbeat, stopNavigation, leaveNavigation,
} from '../services/api'
import { MapEditor } from './MapEditor'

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
const LOCAL_VIEW_M = 8

function transformPoint(pose, [x, y]) {
  const c = Math.cos(pose.yaw)
  const s = Math.sin(pose.yaw)
  return [pose.x + c * x - s * y, pose.y + s * x + c * y]
}

function LidarCanvas({ status, mapImage, tool, pendingGoal, onPick }) {
  const canvasRef = useRef(null)
  const dragRef = useRef(null)
  const viewRef = useRef(null)
  const map = status?.map
  const pose = status?.pose
  const haveMap = Boolean(mapImage && map && status?.mode !== 'off')

  useEffect(() => {
    const canvas = canvasRef.current
    if (!canvas) return
    const rect = canvas.getBoundingClientRect()
    const ratio = window.devicePixelRatio || 1
    canvas.width = Math.round(rect.width * ratio)
    canvas.height = Math.round(rect.height * ratio)
    const ctx = canvas.getContext('2d')
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0)
    const width = rect.width
    const height = rect.height
    ctx.fillStyle = '#050b14'
    ctx.fillRect(0, 0, width, height)

    // World (map frame, metres) to canvas. Map view: north up. Local view: robot forward up.
    let toCanvas
    let scale
    if (haveMap) {
      const mw = map.width * map.resolution
      const mh = map.height * map.resolution
      scale = Math.min(width / mw, height / mh)
      const ox = (width - mw * scale) / 2
      const oy = (height - mh * scale) / 2
      toCanvas = ([x, y]) => [ox + (x - map.origin_x) * scale, oy + (mh - (y - map.origin_y)) * scale]
      ctx.imageSmoothingEnabled = false
      ctx.drawImage(mapImage, ox, oy, mw * scale, mh * scale)
      viewRef.current = { fromCanvas: (cx, cy) => [map.origin_x + (cx - ox) / scale, map.origin_y + mh - (cy - oy) / scale] }
    } else {
      scale = Math.min(width, height) / LOCAL_VIEW_M
      toCanvas = ([x, y]) => [width / 2 - y * scale, height / 2 - x * scale]
      viewRef.current = null
      ctx.strokeStyle = 'rgba(79,195,247,.12)'
      for (let r = 1; r <= LOCAL_VIEW_M / 2; r += 1) {
        ctx.beginPath()
        ctx.arc(width / 2, height / 2, r * scale, 0, Math.PI * 2)
        ctx.stroke()
      }
      // Gate corridors around the robot.
      const settings = status?.gate?.settings
      const directions = status?.gate?.directions
      if (settings) {
        const f = settings.footprint_front_m
        const b = settings.footprint_rear_m
        const w = settings.footprint_half_width_m
        const m = settings.margin_m
        const boxes = {
          front: [[f, w + m], [f + settings.front_stop_m, -(w + m)]],
          rear: [[-b, w + m], [-b - settings.rear_stop_m, -(w + m)]],
          left: [[f + m, w], [-b - m, w + settings.side_stop_m]],
          right: [[f + m, -w], [-b - m, -w - settings.side_stop_m]],
        }
        Object.entries(boxes).forEach(([name, [a, c]]) => {
          const [x1, y1] = toCanvas(a)
          const [x2, y2] = toCanvas(c)
          const blocked = directions?.[name]?.blocked
          ctx.fillStyle = blocked ? 'rgba(255,93,108,.28)' : 'rgba(61,220,151,.10)'
          ctx.strokeStyle = blocked ? 'rgba(255,93,108,.8)' : 'rgba(61,220,151,.4)'
          ctx.fillRect(Math.min(x1, x2), Math.min(y1, y2), Math.abs(x2 - x1), Math.abs(y2 - y1))
          ctx.strokeRect(Math.min(x1, x2), Math.min(y1, y2), Math.abs(x2 - x1), Math.abs(y2 - y1))
        })
        const [fx1, fy1] = toCanvas([f, w])
        const [fx2, fy2] = toCanvas([-b, -w])
        ctx.strokeStyle = '#4fc3f7'
        ctx.strokeRect(Math.min(fx1, fx2), Math.min(fy1, fy2), Math.abs(fx2 - fx1), Math.abs(fy2 - fy1))
      }
    }

    const robot = haveMap ? (pose && pose.age_s < 2 ? pose : null) : { x: 0, y: 0, yaw: 0 }
    // Scan points.
    if (robot && Array.isArray(status?.points)) {
      ctx.fillStyle = status?.gate?.fresh ? '#ff5d6c' : '#7f95b3'
      status.points.forEach((point) => {
        const [cx, cy] = toCanvas(haveMap ? transformPoint(robot, point) : point)
        ctx.fillRect(cx - 1.5, cy - 1.5, 3, 3)
      })
    }
    // Planned path.
    const plan = status?.navigation?.plan
    if (haveMap && plan?.length > 1) {
      ctx.strokeStyle = '#3ddc97'
      ctx.lineWidth = 2
      ctx.beginPath()
      plan.forEach((p, i) => { const [cx, cy] = toCanvas(p); i ? ctx.lineTo(cx, cy) : ctx.moveTo(cx, cy) })
      ctx.stroke()
      ctx.lineWidth = 1
    }
    const arrow = (x, y, yaw, color, size = 14) => {
      const [cx, cy] = toCanvas([x, y])
      const [tx, ty] = toCanvas([x + Math.cos(yaw) * size / scale, y + Math.sin(yaw) * size / scale])
      ctx.strokeStyle = color
      ctx.fillStyle = color
      ctx.lineWidth = 2
      ctx.beginPath(); ctx.arc(cx, cy, 5, 0, Math.PI * 2); ctx.fill()
      ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(tx, ty); ctx.stroke()
      ctx.lineWidth = 1
    }
    // Keep-out zones of the active navigation map.
    if (haveMap && Array.isArray(status?.zones)) {
      ctx.fillStyle = 'rgba(255,152,0,.28)'
      ctx.strokeStyle = '#ff9800'
      ctx.lineWidth = 2
      status.zones.forEach((zone) => {
        const [ax, ay] = toCanvas([zone.x0, zone.y1])
        const [bx, by] = toCanvas([zone.x1, zone.y0])
        ctx.fillRect(ax, ay, bx - ax, by - ay)
        ctx.strokeRect(ax, ay, bx - ax, by - ay)
      })
      ctx.lineWidth = 1
    }
    const goal = status?.navigation?.goal
    if (haveMap && goal) arrow(goal[0], goal[1], goal[2], '#ffb547')
    if (haveMap && pendingGoal) arrow(pendingGoal.x, pendingGoal.y, pendingGoal.yaw, pendingGoal.kind === 'pose' ? '#c792ea' : '#ffb547')
    if (robot) arrow(robot.x, robot.y, robot.yaw, '#4fc3f7', 18)
  }, [status, mapImage, haveMap, map, pose, pendingGoal])

  const point = (event) => {
    const view = viewRef.current
    if (!view) return null
    const rect = canvasRef.current.getBoundingClientRect()
    return view.fromCanvas(event.clientX - rect.left, event.clientY - rect.top)
  }
  const down = (event) => {
    if (!tool) return
    const p = point(event)
    if (p) dragRef.current = p
  }
  const up = (event) => {
    const start = dragRef.current
    dragRef.current = null
    const end = point(event)
    if (!start || !end) return
    const dx = end[0] - start[0]
    const dy = end[1] - start[1]
    // Drag to set heading; a plain click keeps the robot's current heading.
    const yaw = Math.hypot(dx, dy) > 0.1 ? Math.atan2(dy, dx) : (pose?.yaw || 0)
    onPick({ kind: tool, x: start[0], y: start[1], yaw })
  }

  return (
    <canvas ref={canvasRef} className={`lidar-canvas ${tool ? 'picking' : ''}`}
      onPointerDown={down} onPointerUp={up} aria-label="Lidar scan and map" />
  )
}

export function LidarPage() {
  const [status, setStatus] = useState(null)
  const [online, setOnline] = useState(false)
  const [robotMode, setRobotMode] = useState(null)
  const [busy, setBusy] = useState('')
  const [error, setError] = useState('')
  const [mapImage, setMapImage] = useState(null)
  const [selectedMap, setSelectedMap] = useState('')
  const [mapName, setMapName] = useState('')
  const [tool, setTool] = useState(null)
  const [pendingGoal, setPendingGoal] = useState(null)
  const [gateDraft, setGateDraft] = useState(null)
  const [speeds, setSpeeds] = useState({ max_linear: 0.25, max_turn: 0.5 })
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

  useEffect(() => {
    let active = true
    let socket
    let timer
    const connect = () => {
      socket = new WebSocket(getRobotModeWebSocketUrl())
      socket.onmessage = (event) => { try { if (active) setRobotMode(JSON.parse(event.data)) } catch { setRobotMode(null) } }
      socket.onclose = () => { if (active) { setRobotMode(null); timer = window.setTimeout(connect, 1000) } }
    }
    connect()
    return () => { active = false; window.clearTimeout(timer); socket?.close() }
  }, [])

  // Reload the map image when the worker publishes a new version.
  const mapVersion = status?.map?.version
  useEffect(() => {
    if (!mapVersion) { setMapImage(null); return }
    const image = new Image()
    image.onload = () => setMapImage(image)
    image.src = getLidarMapUrl(mapVersion)
  }, [mapVersion])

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
            <label>Max speed (m/s)<input type="number" min="0.05" max="0.3" step="0.05" value={speeds.max_linear} disabled={motion?.running} onChange={(e) => setSpeeds({ ...speeds, max_linear: Number(e.target.value) })} /></label>
            <label>Max turn (rad/s)<input type="number" min="0.1" max="0.6" step="0.05" value={speeds.max_turn} disabled={motion?.running} onChange={(e) => setSpeeds({ ...speeds, max_turn: Number(e.target.value) })} /></label>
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

export default LidarPage
