import { useMapImage } from '../../shared/hooks/useMapImage.js'
import { useLowObstacles } from '../../shared/hooks/useLowObstacles.js'
import { useStatusSocket } from '../../shared/hooks/useStatusSocket.js'
import { LidarCanvas } from '../../shared/components/LidarCanvas.jsx'
import { useState } from 'react'
import { getLidarWebSocketUrl, startLidar, stopLidar, setLidarMode, saveLidarMap, setLidarGate } from '../../shared/api/lidar.js'
import { MapEditor } from './components/MapEditor.jsx'

const DIRECTION_LABELS = { front: 'Front', rear: 'Rear', left: 'Left', right: 'Right' }
const GATE_FIELDS = [
  ['front_stop_m', 'Front stop, lidar (m)', 0.2, 3, 0.05],
  ['depth_front_stop_m', 'Front stop, D415 (m)', 0.3, 3, 0.05],
  ['rear_stop_m', 'Rear stop (m)', 0.1, 3, 0.05],
  ['side_stop_m', 'Side stop (m)', 0.1, 2, 0.05],
  ['margin_m', 'Corridor margin (m)', 0, 0.5, 0.01],
  ['footprint_front_m', 'Body front (m)', 0.05, 1, 0.01],
  ['footprint_rear_m', 'Body rear (m)', 0.05, 1, 0.01],
  ['footprint_half_width_m', 'Body half width (m)', 0.05, 1, 0.01],
  ['min_points', 'Min points', 1, 50, 1],
]

export function LidarSlamPage() {
  const { status, online } = useStatusSocket(getLidarWebSocketUrl)
  const [busy, setBusy] = useState('')
  const [error, setError] = useState('')
  const mapImage = useMapImage(status?.map?.version)
  const lowObstacles = useLowObstacles(status?.low_obstacles?.version)
  const [saved, setSaved] = useState('')
  const [mapName, setMapName] = useState('')
  const [gateDraft, setGateDraft] = useState(null)

  const run = async (name, action) => {
    setBusy(name)
    setError('')
    try { return await action() } catch (failure) { setError(failure.message) } finally { setBusy('') }
    return null
  }

  const motion = status?.motion
  const gate = status?.gate
  const settings = gateDraft || gate?.settings
  const running = Boolean(status?.running)
  const mode = status?.mode || 'off'
  const locked = Boolean(busy) || !online
  const scanFresh = Boolean(gate?.fresh)

  return (
    <div className="lidar-page">
      <section className="panel lidar-view-panel">
        <div className="panel-heading">
          <div><p className="eyebrow">RPLIDAR A2M12 · ROS2</p><h2>{mode === 'off' ? 'Live scan (robot frame)' : mode === 'mapping' ? 'SLAM mapping' : `Navigation · ${status?.map_name || ''}`}</h2></div>
          <span className={`status-pill ${scanFresh ? 'live' : ''}`}><i />{!online ? 'Offline' : scanFresh ? `Scan ${status?.scan?.hz || ''} Hz` : running ? 'Waiting for scan' : 'Stopped'}</span>
        </div>
        <LidarCanvas status={status} mapImage={mapImage} lowObstacles={lowObstacles} />
        <p className="mode-detail">
          {mode === 'off' && 'Robot frame: forward is up. Red points are the newest scan; coloured boxes are the safety corridors. Check the mounting: an object placed in front of the robot must appear above the blue footprint.'}
          {mode === 'mapping' && 'Walk the robot slowly (Console or remote) around the area. Avoid fast turns; scan matching has no wheel odometry. Purple: low obstacles recorded by the D415. It sees about 3 m ahead, so walk slowly towards tables, chairs and boxes. Save the map when the walls look complete.'}
          {mode === 'navigation' && 'A saved map is loaded for Robot Navigation. Orange: keep-out zones. Purple: recorded low obstacles.'}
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
            <button className="button primary" disabled={locked || mode !== 'mapping' || !mapName} onClick={async () => {
              setSaved('')
              const result = await run('save', () => saveLidarMap(mapName))
              if (result) setSaved(result.warning || `Saved ${result.name} with ${result.low_obstacle_cells ? `${result.low_obstacle_cells} cells of low obstacles` : 'no low obstacles'}.`)
            }}>Save map</button>
          </div>
          {saved && <p className="mode-detail">{saved}</p>}
          {mode === 'mapping' && (status?.depth?.ready
            ? <p className="mode-detail">D415: recording low obstacles ({status.low_obstacles?.cells || 0} cells). An object must stay in view for about 2 s.</p>
            : <p className="error-message">Low obstacles are not recorded: {status?.depth?.reason || 'no D415 data'}. Start the D415 and calibrate its floor on the Robot Navigation page; mapping goes on meanwhile. Without it the map has walls only.</p>)}
          <p className="mode-detail">Saved maps: {status?.maps?.length ? status.maps.join(', ') : 'none'}. Load one on the Robot Navigation page to drive on it.</p>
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
          <p className="mode-detail">While the lidar runs, Navigation cannot move into a blocked corridor, and stops when the scan is older than {settings?.max_age_s ?? 0.35} s. While navigating on a map, the same corridors also apply to D415 obstacles, driving ahead needs free floor seen by the D415, the robot slows to 0.2 m/s with an obstacle within 0.5 m ahead, and it cannot move into its keep-out zones{status?.zones?.length ? ` (${status.zones.length} active)` : ''}. Turning stays allowed. Console and Teleoperation are not limited. The lidar sees only at head height; the D415 adds lower objects in front of the robot.</p>
          {gate?.last?.blocked?.length > 0 && gate.last.age_s < 2 && <p className="error-message">Autonomous command limited: {gate.last.blocked.join(', ')}</p>}
          {settings && (
            <details className="lidar-settings">
              <summary>Gate settings</summary>
              <label className="ros2-check"><input type="checkbox" checked={settings.enabled} onChange={(e) => setGateDraft({ ...settings, enabled: e.target.checked })} />Gate enabled</label>
              <div className="ros2-settings">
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

        {(error || status?.error) && <p role="alert" className="error-message">{error || status?.error}</p>}
        <details className="ros2-topics"><summary>Lidar ROS2 log</summary>
          {status?.output?.length > 0 ? <pre>{status.output.join('\n')}</pre> : <p className="mode-detail">No output yet.</p>}
        </details>
      </div>

      <MapEditor maps={status?.maps} activeMap={mode === 'navigation' ? status?.map_name : null}
        initialMap={status?.map_name || status?.maps?.[status.maps.length - 1] || ''} disabled={!online} />
    </div>
  )
}

export default LidarSlamPage
