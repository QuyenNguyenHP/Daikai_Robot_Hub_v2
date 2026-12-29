import { useEffect, useState } from 'react'
import { LidarCanvas, LOW_OBSTACLE_COLOR } from '../../shared/components/LidarCanvas.jsx'
import { useLowObstacles } from '../../shared/hooks/useLowObstacles.js'
import { useMapImage } from '../../shared/hooks/useMapImage.js'
import { useRobotMode } from '../../shared/hooks/useRobotMode.js'
import { useRos2Session } from '../../shared/hooks/useRos2Session.js'
import { startRos2Camera } from '../../shared/api/camera.js'
import { setLidarMode, startLidar } from '../../shared/api/lidar.js'
import { autoLocalizeLidar, checkPath, setLidarInitialPose, startNavigation, startPath, stopNavigation } from './api.js'
import { CameraView, DepthPanel } from './components/DepthPanel.jsx'
import { useNavigationSession } from './hooks/useNavigationSession.js'

const toDegrees = (yaw) => Math.round(yaw * 180 / Math.PI)
// Wrapped to -180..180 degrees.
const toYaw = (degrees) => Math.atan2(Math.sin(degrees * Math.PI / 180), Math.cos(degrees * Math.PI / 180))

function Check({ ready, label, detail, children }) {
  return <li className={ready ? 'ready' : ''}><span aria-label={ready ? 'Ready' : 'Not ready'}>{ready ? '✓' : '○'}</span><div>{label}{detail && <><br /><small>{detail}</small></>}</div>{children}</li>
}

export function RobotNavigationPage() {
  const { status, online, busy, error, run } = useNavigationSession()
  const camera = useRos2Session()
  const { mode: robotMode } = useRobotMode()
  const mapImage = useMapImage(status?.map?.version)
  const lowObstacles = useLowObstacles(status?.low_obstacles?.version)
  const [selectedMap, setSelectedMap] = useState('')
  const [tool, setTool] = useState(null)
  const [pendingGoal, setPendingGoal] = useState(null)
  const [pathPoints, setPathPoints] = useState([])
  const [pathYaw, setPathYaw] = useState(null)      // null: heading in which the robot arrives
  const [pathCheck, setPathCheck] = useState(null)
  const [speeds, setSpeeds] = useState({ max_linear: 0.4, max_turn: 1.0 })

  useEffect(() => {
    if (!selectedMap && status?.maps?.length) setSelectedMap(status.map_name || status.maps[status.maps.length - 1])
  }, [status?.maps, status?.map_name, selectedMap])

  const clearPath = () => {
    setPathPoints([])
    setPathYaw(null)
  }

  // Ask the backend for the path it would follow; the start checks it again.
  useEffect(() => {
    setPathCheck(null)
    if (!pathPoints.length) return undefined
    let current = true
    const timer = window.setTimeout(async () => {
      try {
        const result = await checkPath({ points: pathPoints, yaw: pathYaw })
        if (current) setPathCheck(result)
      } catch (failure) { if (current) setPathCheck({ ok: false, reason: failure.message }) }
    }, 250)
    return () => {
      current = false
      window.clearTimeout(timer)
    }
  }, [pathPoints, pathYaw])

  // Points and goals belong to one map.
  useEffect(() => {
    setPathPoints([])
    setPathYaw(null)
    setPendingGoal(null)
    setTool(null)
  }, [status?.map_name, status?.mode])

  const start = async (send) => {
    if (await run('navigate', send)) {
      setPendingGoal(null)
      setTool(null)
      clearPath()
    }
  }

  const pick = (selection) => {
    if (selection.kind === 'path') {
      setPathPoints((points) => (points.length < 50 ? [...points, { x: selection.x, y: selection.y }] : points))
      return
    }
    setTool(null)
    if (selection.kind === 'pose') {
      void run('pose', () => setLidarInitialPose({ x: selection.x, y: selection.y, yaw: selection.yaw }))
    } else {
      clearPath()
      setPendingGoal(selection)
    }
  }

  const motion = status?.motion
  const nav = status?.navigation
  const depth = status?.depth
  const lidarRunning = Boolean(status?.running)
  const mode = status?.mode || 'off'
  const locked = Boolean(busy) || !online
  const scanFresh = Boolean(status?.gate?.fresh)
  const localization = status?.localization
  const localizing = localization?.state === 'waiting' || localization?.state === 'running'
  const fsm = robotMode?.fsm_id
  const locomotion = fsm === 811 || fsm === 816
  const cameraReady = Boolean(camera.online && camera.status?.connected && camera.status?.depth_enabled)
  const rgbOnly = Boolean(camera.status?.active && !camera.status?.depth_enabled)
  const cannotStart = locked || localizing || mode !== 'navigation' || !locomotion || robotMode?.stale || robotMode?.control_busy || !scanFresh || !depth?.ready

  return (
    <div className="lidar-page navigation-page">
      <section className="panel lidar-view-panel">
        <div className="panel-heading">
          <div><p className="eyebrow">LIDAR MAP + D415 DEPTH</p><h2>{mode === 'navigation' ? `Navigation · ${status?.map_name || ''}` : 'Robot Navigation'}</h2></div>
          {motion?.running && <button className="button danger" disabled={motion.stop_requested} onClick={() => run('stop-nav', stopNavigation)}>{motion.stop_requested ? 'Stopping…' : 'Stop navigation'}</button>}
          <span className={`status-pill ${motion?.running ? 'live' : ''}`}><i />{!online ? 'Offline' : motion?.running ? 'Driving' : mode === 'navigation' ? 'Map loaded' : 'No map loaded'}</span>
        </div>
        <LidarCanvas status={status} mapImage={mapImage} lowObstacles={lowObstacles} tool={tool} pendingGoal={pendingGoal} drawnPath={{ points: pathPoints, check: pathCheck }} onPick={pick} />
        <div className="navigation-legend">
          <span><i style={{ background: '#4fc3f7' }} />Robot</span><span><i style={{ background: '#ff5d6c' }} />Lidar</span><span><i style={{ background: '#ffd54f' }} />D415 obstacle</span><span><i style={{ background: '#3ddc97' }} />Planned path</span><span><i style={{ background: '#ff9800' }} />Keep-out zone</span>{lowObstacles.length > 0 && <span><i style={{ background: LOW_OBSTACLE_COLOR }} />Recorded low obstacle</span>}
        </div>
        {mode === 'navigation' && <p className="mode-detail">The robot localizes itself once when the map loads. If the red scan does not line up with the walls, press "Auto localize", or "Set initial pose" by hand. Zoom with the mouse wheel or the buttons; drag to move the map (with the right button while picking).</p>}
      </section>

      <CameraView depth={depth} />

      <div className="lidar-side navigation-controls">
        <section className="panel lidar-panel">
          <div className="panel-heading"><div><p className="eyebrow">BEFORE DRIVING</p><h2>Sensors & map</h2></div></div>
          <ul className="navigation-checks">
            <Check ready={scanFresh} label="Lidar" detail={status?.configuration_error || (lidarRunning && !scanFresh ? 'Waiting for the scan' : null)}>
              {!lidarRunning && <button className="button primary" disabled={locked || !status?.configured} onClick={() => run('start', startLidar)}>Start</button>}
            </Check>
            <Check ready={lidarRunning && status?.odometry === 'imu'} label="Robot IMU" detail={!lidarRunning ? 'Used once the lidar runs' : status?.odometry === 'imu' ? null : 'No heading from the robot: the map position drifts in turns'} />
            <Check ready={cameraReady} label="D415 camera" detail={rgbOnly ? 'Runs without depth: stop it in System Services, then start it here' : camera.status?.active && !cameraReady ? 'Waiting for images' : null}>
              {!camera.status?.active && <button className="button primary" disabled={camera.locked || camera.status?.configured === false} onClick={() => camera.run('camera', () => startRos2Camera(false, 'rgb_depth'))}>Start</button>}
            </Check>
            <Check ready={mode === 'navigation'} label="Map" detail={mode === 'mapping' ? 'Mapping is running on the Lidar & SLAM page; loading a map ends it' : mode === 'navigation' ? status.map_name : 'Create maps on the Lidar & SLAM page'} />
            <Check ready={Boolean(depth?.ready)} label="Obstacle detection" detail={mode === 'navigation' ? depth?.reason : 'Starts with the map'} />
            <Check ready={locomotion && !robotMode?.stale} label="Robot in locomotion mode" detail={`FSM ${fsm ?? '—'}, needs 811 or 816`} />
          </ul>
          <div className="lidar-row">
            <select className="lidar-input" aria-label="Saved map" value={selectedMap} onChange={(e) => setSelectedMap(e.target.value)} disabled={!status?.maps?.length}>
              {!status?.maps?.length && <option value="">No saved maps</option>}
              {(status?.maps || []).map((name) => <option key={name} value={name}>{name}</option>)}
            </select>
            <button className="button primary" disabled={locked || !lidarRunning || !selectedMap || motion?.running} onClick={() => run('navigation', () => setLidarMode('navigation', selectedMap))}>{busy === 'navigation' ? 'Loading…' : mode === 'navigation' ? 'Reload map' : 'Load map'}</button>
          </div>
          {(camera.error || camera.status?.error) && <p className="error-message">{camera.error || camera.status?.error}</p>}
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
            <button className={`button secondary ${tool === 'path' ? 'active' : ''}`} disabled={mode !== 'navigation' || motion?.running || localizing} onClick={() => {
              setPendingGoal(null)
              setTool(tool === 'path' ? null : 'path')
            }}>{tool === 'path' ? 'Done drawing' : 'Draw path'}</button>
          </div>
          {tool === 'path' && <p className="mode-detail">Click the points in order. The robot walks from where it stands through each point, on this line. If the lidar or the D415 sees something new in the way, it goes around it and returns to the line.</p>}
          {tool && tool !== 'path' && <p className="mode-detail">Press on the map to set the position, then drag to point the arrow where the robot should face.{tool === 'goal' ? ' You can fine-tune the heading afterwards.' : ''}</p>}
          {localization?.state === 'waiting' && <p className="mode-detail">{localization.after_stop ? 'Navigation ended: localizing once the robot is still. Do not move it…' : 'Map loaded: localizing automatically once Nav2 reports a pose…'}</p>}
          {localization?.state === 'running' && <p className="mode-detail">Matching the scan to the map…</p>}
          {localization?.state === 'failed' && <p className="error-message">{localization.auto ? 'Automatic localization' : 'Auto localize'} did not set a pose: {localization.reason}</p>}
          {localization?.state === 'ok' && <p className="mode-detail">{localization.auto ? 'Localized automatically' : 'Localized'} at x {localization.x.toFixed(2)} m, y {localization.y.toFixed(2)} m, heading {(localization.yaw * 180 / Math.PI).toFixed(0)}° · {Math.round(localization.inliers * 100)}% of scan points on walls (mean {(localization.mean_m * 100).toFixed(1)} cm). Check that the red scan lines up with the walls.</p>}
          <div className="ros2-settings">
            <label>Max speed (m/s)<input type="number" min="0.05" max="0.5" step="0.05" value={speeds.max_linear} disabled={motion?.running} onChange={(e) => setSpeeds({ ...speeds, max_linear: Number(e.target.value) })} /></label>
            <label>Max turn (rad/s)<input type="number" min="0.1" max="1.0" step="0.05" value={speeds.max_turn} disabled={motion?.running} onChange={(e) => setSpeeds({ ...speeds, max_turn: Number(e.target.value) })} /></label>
          </div>
          {pathPoints.length > 0 && !motion?.running && (
            <>
              <div className="ros2-controls">
                <button className="button secondary" disabled={Boolean(busy)} onClick={() => setPathPoints((points) => points.slice(0, -1))}>Undo point</button>
                <button className="button secondary" disabled={Boolean(busy)} onClick={clearPath}>Clear path</button>
              </div>
              {!pathCheck && <p className="mode-detail">Checking the path…</p>}
              {pathCheck && !pathCheck.ok && <p className="error-message">Path refused: {pathCheck.reason}{pathCheck.at ? ' See the red circle.' : ''}</p>}
              {pathCheck?.ok && (
                <>
                  <p className="mode-detail">Path: {pathPoints.length} points, {pathCheck.length_m.toFixed(1)} m from the robot.</p>
                  {pathCheck.sharp_corners.length > 0 && <p className="error-message">{pathCheck.sharp_corners.length} sharp corner(s), circled in orange: the robot stops there and turns in place. Spread the points out to round it.</p>}
                  <label className="lidar-heading">Final heading: {toDegrees(pathCheck.poses[pathCheck.poses.length - 1][2])}°{pathYaw === null ? ' (as it arrives)' : ''}
                    <input type="range" min="-180" max="180" step="5" value={toDegrees(pathYaw ?? pathCheck.poses[pathCheck.poses.length - 1][2])} disabled={busy === 'navigate'}
                      onChange={(e) => setPathYaw(toYaw(Number(e.target.value)))} />
                  </label>
                </>
              )}
            </>
          )}
          {pendingGoal && (
            <>
              <p className="mode-detail">Goal: x {pendingGoal.x.toFixed(2)} m, y {pendingGoal.y.toFixed(2)} m</p>
              <label className="lidar-heading">Goal heading: {toDegrees(pendingGoal.yaw)}°
                <input type="range" min="-180" max="180" step="5" value={toDegrees(pendingGoal.yaw)} disabled={motion?.running || busy === 'navigate'}
                  onChange={(e) => { const yaw = toYaw(Number(e.target.value)); setPendingGoal((goal) => goal && { ...goal, yaw }) }} />
              </label>
              <p className="mode-detail">0° = right on the map, 90° = up, ±180° = left, -90° = down.</p>
            </>
          )}
          <div className="ros2-controls">
            {motion?.running
              ? <button className="button danger" disabled={motion.stop_requested} onClick={() => run('stop-nav', stopNavigation)}>{motion.stop_requested ? 'Stopping…' : 'Stop navigation'}</button>
              : pathPoints.length > 0
                ? <button className="button primary" disabled={cannotStart || !pathCheck?.ok}
                  onClick={() => start(() => startPath({ points: pathPoints, yaw: pathYaw, ...speeds }))}>Follow path</button>
                : <button className="button primary" disabled={cannotStart || !pendingGoal}
                  onClick={() => start(() => startNavigation({ x: pendingGoal.x, y: pendingGoal.y, yaw: pendingGoal.yaw, ...speeds }))}>Go to goal</button>}
          </div>
          {motion?.running && motion.waiting && (
            <p className="navigation-alert" role="alert"><strong>Cannot reach the goal right now</strong>
              {motion.waiting.reason.charAt(0).toUpperCase() + motion.waiting.reason.slice(1)}. The robot waits and keeps looking; navigation stops in {Math.max(0, motion.waiting.limit_s - motion.waiting.seconds)} s.</p>
          )}
          {motion?.running && nav?.detour === 'around' && <p className="mode-detail">Going around an obstacle on the drawn path.</p>}
          {motion?.running && nav?.detour === 'blocked' && <p className="error-message">No way around the obstacle yet. The robot waits and keeps looking.</p>}
          <p className="mode-detail">{motion?.state || 'Stopped'}{motion?.velocity && motion.running ? ` · vx ${motion.velocity[0].toFixed(2)} m/s, wz ${motion.velocity[2].toFixed(2)} rad/s` : ''}</p>
          <p className="mode-detail">Requires FSM 811/816 (now {fsm ?? '—'}), a fresh lidar scan and D415 depth, and the safety gate enabled (Lidar & SLAM page). Leaving or hiding this page stops the robot. Keep the remote stop ready.</p>
          {motion?.error && <p className={motion.error.startsWith('Cannot reach') ? 'navigation-alert' : 'error-message'} role="alert">{motion.error}</p>}
        </section>

        <DepthPanel depth={depth} gate={status?.gate?.settings} locked={locked || Boolean(motion?.running)} busy={busy} run={run} />

        {(error || status?.error) && <p role="alert" className="error-message">{error || status?.error}</p>}
        <p className="mode-detail">Lidar and depth are not safety-rated sensors. The D415 sees only ahead and misses glass, shiny surfaces and objects lower than about 10–15 cm.</p>
      </div>
    </div>
  )
}
