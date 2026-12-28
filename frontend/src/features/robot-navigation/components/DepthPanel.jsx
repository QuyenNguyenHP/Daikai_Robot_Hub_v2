import { useEffect, useState } from 'react'
import { calibrateDepth, getDepthPictureUrl, setDepthForward } from '../api.js'

const PICTURE_MS = 500

export function DepthPanel({ depth, locked, busy, run }) {
  const [version, setVersion] = useState(0)
  const [forward, setForward] = useState(null)
  const live = Boolean(depth?.running && depth.age_s != null && depth.age_s < 1.5)
  const mount = depth?.mount

  useEffect(() => {
    if (!live) return undefined
    setVersion(Date.now())
    const timer = window.setInterval(() => setVersion(Date.now()), PICTURE_MS)
    return () => window.clearInterval(timer)
  }, [live])

  const front = depth?.directions?.front
  const pill = !live ? 'No depth' : !depth.ready ? 'Not ready' : depth.blind ? 'Covered' : front?.blocked ? 'Obstacle ahead' : 'Clear ahead'
  const nearFloor = mount?.floor_visible_from_m
  return (
    <section className="panel lidar-panel">
      <div className="panel-heading">
        <div><p className="eyebrow">D415 · DEPTH</p><h2>Obstacle detection</h2></div>
        <span className={`status-pill ${depth?.ready && !depth.blind && !front?.blocked ? 'live' : ''}`}><i />{pill}</span>
      </div>
      {live && version > 0
        ? <img className="navigation-depth-picture" src={getDepthPictureUrl(version)} alt="D415 depth with detected obstacles and floor" />
        : <p className="mode-detail">Start the D415 and load a map to see the depth picture.</p>}
      {live && <div className="navigation-legend"><span><i style={{ background: '#ff4650' }} />Obstacle</span><span><i style={{ background: '#28aa6e' }} />Floor</span><span>{depth.hz} Hz{front?.nearest_m != null ? ` · nearest ahead ${front.nearest_m.toFixed(2)} m` : ''}</span></div>}
      {depth?.running && depth.reason && <p className="error-message">{depth.reason}.</p>}
      {mount && <p className="mode-detail">Camera {mount.height_m.toFixed(2)} m above the floor, tilted down {mount.pitch_deg.toFixed(0)}°{nearFloor ? `; it sees the floor from ${nearFloor.toFixed(1)} m ahead` : ''}.</p>}
      {mount && (nearFloor === null || nearFloor > 1.8) && <p className="error-message">The camera looks too far up to see low obstacles close to the robot. Tilt it down (about 30°) and calibrate again.</p>}
      <div className="ros2-controls">
        <button className={`button ${depth?.calibrated ? 'secondary' : 'primary'}`} disabled={locked || !live} onClick={() => run('calibrate', calibrateDepth)}>{busy === 'calibrate' ? 'Calibrating…' : 'Calibrate floor'}</button>
      </div>
      <p className="mode-detail">Calibrate with the robot standing still and about 2 m of clear, flat floor in front of it. Repeat it whenever the camera or the head moves.</p>
      {mount && (
        <div className="navigation-forward">
          <label>Camera ahead of robot centre (m)
            <input className="lidar-input" type="number" min="-0.5" max="0.5" step="0.01" value={forward ?? mount.forward_m} disabled={locked} onChange={(e) => setForward(e.target.value)} />
          </label>
          <button className="button secondary" disabled={locked || !live || forward === null || forward === ''} onClick={async () => { if (await run('forward', () => setDepthForward(Number(forward)))) setForward(null) }}>Save</button>
        </div>
      )}
    </section>
  )
}
