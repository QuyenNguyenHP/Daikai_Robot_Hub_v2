import { useEffect, useState } from 'react'
import { calibrateDepth, getDepthPictureUrl, setDepthForward } from '../api.js'

const PICTURE_MS = 500

export function DepthPanel({ depth, gate, locked, busy, run }) {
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
  const pill = !live ? 'No depth' : !depth.ready ? 'Not ready' : depth.blind ? 'Covered' : front?.blocked ? 'Obstacle ahead' : !depth.floor_clear ? 'No free floor' : 'Clear ahead'
  const nearFloor = mount?.floor_visible_from_m
  return (
    <section className="panel lidar-panel">
      <div className="panel-heading">
        <div><p className="eyebrow">D415 · DEPTH</p><h2>Obstacle detection</h2></div>
        <span className={`status-pill ${depth?.ready && !depth.blind && !front?.blocked && depth.floor_clear ? 'live' : ''}`}><i />{pill}</span>
      </div>
      {live && version > 0
        ? <div className="navigation-pictures">
          <figure><img className="navigation-depth-picture" src={getDepthPictureUrl('color', version)} alt="D415 colour picture with the lane ahead and obstacles" /><figcaption>RGB</figcaption></figure>
          <figure><img className="navigation-depth-picture" src={getDepthPictureUrl('depth', version)} alt="D415 depth with the lane ahead and obstacles" /><figcaption>Depth</figcaption></figure>
        </div>
        : <p className="mode-detail">Start the D415 and load a map (or start mapping) to see the depth picture.</p>}
      {live && <div className="navigation-legend"><span><i style={{ background: '#ff4650' }} />In the lane</span><span><i style={{ background: '#ffcd46' }} />Beside it</span><span><i style={{ background: '#28aa6e' }} />Free floor ahead</span><span><i style={{ background: '#ffffff' }} />Stop line</span><span>{depth.hz} Hz{front?.nearest_m != null ? ` · nearest ahead ${front.nearest_m.toFixed(2)} m` : ''}</span></div>}
      {live && gate && <p className="mode-detail">The robot drives ahead only with free floor in the lane and no obstacle in it: {(2 * (gate.footprint_half_width_m + gate.margin_m)).toFixed(2)} m wide, {gate.depth_front_stop_m.toFixed(2)} m from its front ({gate.front_stop_m.toFixed(2)} m for the lidar). Obstacles beside the lane are planned around.</p>}
      {depth?.ready && !depth.floor_clear && !front?.blocked && <p className="error-message">The D415 sees no free floor ahead ({Math.round((depth.floor_share || 0) * 100)}% of the lane, 70% needed). The robot can only turn.</p>}
      {depth?.running && depth.reason && <p className="error-message">{depth.reason}.</p>}
      {mount && <p className="mode-detail">Camera {mount.height_m.toFixed(2)} m above the floor, tilted down {mount.pitch_deg.toFixed(0)}°{nearFloor ? `; it sees the floor from ${nearFloor.toFixed(1)} m ahead` : ''}.</p>}
      {mount && (nearFloor === null || nearFloor > 1.8) && <p className="error-message">The camera looks too far up to see low obstacles close to the robot. Tilt it down (about 30°) and calibrate again.</p>}
      <div className="ros2-controls">
        <button className={`button ${depth?.calibrated ? 'secondary' : 'primary'}`} disabled={locked || !live} onClick={() => run('calibrate', calibrateDepth)}>{busy === 'calibrate' ? 'Calibrating…' : 'Calibrate floor'}</button>
      </div>
      <p className="mode-detail">Calibrate with the robot standing still and about 2 m of clear, flat floor in front of it. Repeat it whenever the camera or the head moves. During mapping it starts the recording of low obstacles again.</p>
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
