import { useEffect, useState } from 'react'
import { calibrateDepth, getCameraPictureUrl, setDepthForward } from '../api.js'

const PICTURE_MS = 66      // 15 pictures a second, like the camera
const RETRY_MS = 500

// Pictures are loaded as long as the worker sends frames.
const isLive = (depth) => Boolean(depth?.running && depth.age_s != null && depth.age_s < 1.5)

export function CameraView({ depth }) {
  const [picture, setPicture] = useState(null)
  const live = isLive(depth)

  useEffect(() => {
    if (!live) return undefined
    // The next picture is asked for only when the last one is here: on a slow
    // connection the rate drops, but the picture never lags behind.
    let timer
    let active = true
    const load = () => {
      const started = performance.now()
      const image = new Image()
      const next = (wait) => { if (active) timer = window.setTimeout(load, wait) }
      image.onload = () => {
        if (active) setPicture(image.src)
        next(Math.max(0, PICTURE_MS - (performance.now() - started)))
      }
      image.onerror = () => next(RETRY_MS)
      image.src = getCameraPictureUrl(Date.now())
    }
    load()
    return () => { active = false; window.clearTimeout(timer) }
  }, [live])

  const front = depth?.directions?.front
  const side = !live || !depth.ready || !front?.at || Math.abs(front.at[1]) < 0.1 ? null : front.at[1] > 0 ? 'left' : 'right'
  const pill = !live ? 'No picture' : !depth.ready ? 'Not ready' : depth.blind ? 'Covered' : front?.blocked ? 'Obstacle ahead' : !depth.floor_clear ? 'No free floor' : front?.slow ? 'Slow: obstacle near' : 'Clear ahead'
  return (
    <section className="panel lidar-view-panel">
      <div className="panel-heading">
        <div><p className="eyebrow">D415 · RGB</p><h2>Obstacle detection</h2></div>
        <span className={`status-pill ${depth?.ready && !depth.blind && !front?.blocked && depth.floor_clear ? 'live' : ''}`}><i />{pill}</span>
      </div>
      {live && picture
        ? <div className="navigation-picture-frame">
          <img className="navigation-picture" src={picture} alt="D415 colour picture with the lane ahead and obstacles" />
          {side && <span className={`navigation-side ${side} ${front.blocked ? 'blocked' : ''}`} aria-label={`Obstacle on the ${side}`}>{side === 'left' ? '◀' : '▶'}</span>}
        </div>
        : <div className="navigation-picture navigation-picture-empty">Start the D415 and load a map to see the camera.</div>}
      <div className="navigation-legend"><span><i style={{ background: '#ff4650' }} />In the way: stop</span><span><i style={{ background: '#ff821e' }} />At the edge: slow</span><span><i style={{ background: '#ffcd46' }} />Beside it</span><span><i style={{ background: '#28aa6e' }} />Free floor ahead</span><span><i style={{ background: '#ffffff' }} />Stop line</span>{live && <span>{depth.hz} Hz{front?.nearest_m != null ? ` · nearest ahead ${front.nearest_m.toFixed(2)} m` : ''}</span>}</div>
      {live && depth.ready && depth.obstacle && <p className={front?.blocked ? 'error-message' : 'mode-detail'}>{front?.blocked ? 'Obstacle' : 'Driving slowly: obstacle'} {depth.obstacle}.</p>}
      {depth?.ready && !depth.floor_clear && !front?.blocked && <p className="error-message">The D415 sees no free floor ahead ({Math.round((depth.floor_share || 0) * 100)}% of the lane, 70% needed). The robot can only turn.</p>}
      {depth?.running && depth.reason && <p className="error-message">{depth.reason}.</p>}
    </section>
  )
}

export function DepthPanel({ depth, gate, locked, busy, run }) {
  const [forward, setForward] = useState(null)
  const live = isLive(depth)
  const mount = depth?.mount
  const nearFloor = mount?.floor_visible_from_m
  return (
    <section className="panel lidar-panel">
      <div className="panel-heading"><div><p className="eyebrow">D415 · SETUP</p><h2>Camera calibration</h2></div></div>
      {gate && <p className="mode-detail">The robot drives ahead only with free floor in the lane and no obstacle in it: {(2 * gate.footprint_half_width_m).toFixed(2)} m wide, {gate.depth_front_stop_m.toFixed(2)} m from its front ({gate.front_stop_m.toFixed(2)} m for the lidar). An obstacle up to {(gate.margin_m * 100).toFixed(0)} cm beside the lane slows it to 0.2 m/s; others are planned around.</p>}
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
