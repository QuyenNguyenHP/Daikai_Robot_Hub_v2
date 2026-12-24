import { useEffect, useRef, useState } from 'react'
import { manualArmCommand, getManualArmSettings, gripperCommand, getRobotControlStatus } from '../../../shared/api/control.js'
import { getRobotIMUWebSocketUrl } from '../../../shared/api/telemetry.js'
import { getGripperCameraUrl } from '../api.js'

const names = ['Shoulder · Pitch', 'Shoulder · Roll', 'Shoulder · Yaw', 'Elbow', 'Wrist · Roll']
const right = [-0.092380, 0.015358, 0.145309, -0.068757, 0.064654]
const left = right.map((q, i) => [1, 2, 4].includes(i) ? -q : q)
const groups = [{ label: 'Left arm', start: 15, values: left }, { label: 'Right arm', start: 22, values: right }]
const home = Object.fromEntries(groups.flatMap(g => g.values.map((q, i) => [g.start + i, q])))
// Both grippers share one servo bus. Right is capped at 50% opening, left uses its full range.
const grippers = [
  { side: 'left', id: 4, label: 'Left gripper', max: 100 },
  { side: 'right', id: 6, label: 'Right gripper', max: 50 },
]
const initialOpening = Object.fromEntries(grippers.map(g => [g.side, g.max]))
const angle = (value) => Number.isFinite(value) ? `${(value * 180 / Math.PI).toFixed(1)}°` : '—'

export function ManualArmPanel({ questUsesGripperCamera = false }) {
  const [joints, setJoints] = useState({})
  const [measured, setMeasured] = useState(null)
  const [settings, setSettings] = useState(null)
  const [settingsError, setSettingsError] = useState('')
  const [speed, setSpeed] = useState(null)
  const [status, setStatus] = useState(null)
  const [busy, setBusy] = useState(false)
  const [message, setMessage] = useState('')
  const [gripperState, setGripperState] = useState({})
  const [opening, setOpening] = useState(initialOpening)
  const [cameraOpen, setCameraOpen] = useState(false)
  const [cameraError, setCameraError] = useState(false)
  const [cameraRotation, setCameraRotation] = useState(180)
  useEffect(() => {
    if (questUsesGripperCamera) {
      setCameraOpen(false)
      setCameraError(false)
    }
  }, [questUsesGripperCamera])
  const inFlight = useRef(false)
  const holding = useRef(false)
  const pendingPose = useRef(null)
  const pendingStop = useRef(false)
  const pendingSpeed = useRef(false)
  const speedRef = useRef(null)
  const mounted = useRef(false)
  const liveSend = useRef(null)
  const commandVersion = useRef(0)
  useEffect(() => {
    let alive = true
    getManualArmSettings().then(result => {
      if (!alive) return
      setSettings(result)
      speedRef.current = result.default_speed_deg_s ?? result.max_speed_deg_s
      setSpeed(speedRef.current)
    }).catch(error => {
      if (alive) setSettingsError(error.message)
    })
    return () => { alive = false }
  }, [])
  useEffect(() => {
    let alive = true
    let socket
    let reconnect
    let stale
    const connect = () => {
      socket = new WebSocket(getRobotIMUWebSocketUrl())
      socket.onmessage = event => {
        if (!alive) return
        clearTimeout(stale)
        try {
          setMeasured(JSON.parse(event.data).arm_joints_rad ?? null)
        } catch {
          setMeasured(null)
        }
        stale = setTimeout(() => setMeasured(null), 1200)
      }
      socket.onclose = () => {
        if (!alive) return
        clearTimeout(stale)
        setMeasured(null)
        reconnect = setTimeout(connect, 1000)
      }
    }
    connect()
    return () => {
      alive = false
      clearTimeout(reconnect)
      clearTimeout(stale)
      socket?.close()
    }
  }, [])
  useEffect(() => {
    mounted.current = true
    const timer = setInterval(() => {
      if (inFlight.current) return
      if (pendingStop.current) {
        pendingStop.current = false
        void liveSend.current('stop')
      } else if (pendingPose.current) {
        const pose = pendingPose.current
        pendingPose.current = null
        pendingSpeed.current = false
        void liveSend.current('apply', pose, true)
      } else if (pendingSpeed.current && holding.current) {
        pendingSpeed.current = false
        void liveSend.current('speed', {}, true)
      }
    }, 150)
    return () => {
      mounted.current = false
      pendingPose.current = null
      pendingStop.current = false
      clearInterval(timer)
    }
  }, [])
  useEffect(() => {
    let alive = true
    let polling = false
    const poll = async () => {
      if (polling) return
      polling = true
      const version = commandVersion.current
      try {
        const result = holding.current
          ? await manualArmCommand('heartbeat') : await getRobotControlStatus()
        if (alive && version === commandVersion.current) {
          setStatus(result)
          if (!result.manual_arm_active && holding.current) {
            holding.current = false
            pendingPose.current = null
            setJoints({})
            setMessage(result.error || 'Arm control released.')
          }
        }
      } catch (error) {
        if (alive && version === commandVersion.current) {
          pendingPose.current = null
          setStatus(null)
          setMessage(error.message)
        }
      } finally { polling = false }
    }
    void poll()
    const timer = setInterval(poll, 1000)
    return () => {
      alive = false
      clearInterval(timer)
      // Backend releases automatically after six seconds without this view.
      holding.current = false
    }
  }, [])
  const send = async (action, pose = {}, live = false) => {
    if (action === 'stop') {
      pendingSpeed.current = false
      pendingPose.current = null
      if (inFlight.current) { pendingStop.current = true; return }
    }
    if (inFlight.current) return
    inFlight.current = true
    commandVersion.current += 1
    if (!live) setBusy(true)
    setMessage('')
    try {
      const result = await manualArmCommand(action, pose, action === 'stop' ? undefined : speedRef.current)
      if (!mounted.current) return
      holding.current = action !== 'stop' && result.manual_arm_active
      setStatus(result)
      if (action === 'stop') setJoints({})
      setMessage(action === 'stop' ? 'Arm control released.' : action === 'speed' ? 'Arm speed updated.' : 'Pose accepted.')
    } catch (error) {
      pendingPose.current = null
      if (mounted.current) {
        setJoints({})
        setMessage(error.message)
      }
    }
    finally { inFlight.current = false; if (mounted.current) setBusy(false) }
  }
  liveSend.current = send
  const updatePose = (patch) => {
    setJoints(current => ({ ...current, ...patch }))
    // Only send explicitly edited joints. Coalesce pending changes without
    // adding untouched joints from the displayed Home defaults.
    pendingPose.current = { ...pendingPose.current, ...patch }
  }
  const grip = async (gripper, action) => {
    if (inFlight.current) return
    inFlight.current = true
    setBusy(true)
    try {
      const result = await gripperCommand(action, action === 'set' ? opening[gripper.side] : undefined, gripper.side)
      setGripperState(current => ({ ...current, [gripper.side]: result }))
      if (action === 'open') setOpening(current => ({ ...current, [gripper.side]: gripper.max }))
      if (action === 'close') setOpening(current => ({ ...current, [gripper.side]: 0 }))
      setMessage(result?.control === 'web' && action !== 'status'
        ? `${gripper.label} target sent through teleoperation. Moving the ${gripper.side} Quest trigger takes control back.`
        : `${gripper.label} updated.`)
    }
    catch (error) { setMessage(error.message) }
    finally { inFlight.current = false; setBusy(false) }
  }
  const ready = status?.configured && [811, 816].includes(status?.last_fsm_id)
  const locked = busy || !settings || !ready || (status?.polishing_active && !status?.manual_arm_active)
  return <section className="panel manual-arm-panel" aria-label="Manual arm and gripper controls">
    <div className="panel-heading"><div><p className="eyebrow">MANUAL ARM & GRIPPER</p><h2>Arm control</h2></div>
      <span className="status-pill">{status?.manual_arm_active ? 'Holding pose' : ready ? 'Ready' : 'Requires FSM 811 or 816'}</span></div>
    <p className="control-safety">Drag a slider to move one joint. Home is polishing Pose 1. Check clearance between the arms, body, and gripper before moving through a wide range.</p>
    {settings && <label className="manual-joint">
      <span>Arm speed <output>{speed}°/s</output></span>
      <input aria-label="Arm speed" type="range" min={settings.min_speed_deg_s} max={settings.max_speed_deg_s}
        step="1" value={speed} style={{ '--range-progress': `${100 * (speed - settings.min_speed_deg_s) / (settings.max_speed_deg_s - settings.min_speed_deg_s)}%` }}
        onChange={event => {
          speedRef.current = Number(event.target.value)
          setSpeed(speedRef.current)
          pendingSpeed.current = holding.current || inFlight.current
        }} />
    </label>}
    {settingsError && <p role="alert">Arm limits unavailable. {settingsError}</p>}
    <div className="manual-arm-grid">{groups.map(g => <fieldset key={g.start} disabled={locked}>
      <legend>{g.label}</legend>
      {g.values.map((q, i) => {
        const id = g.start + i
        const actual = measured?.[id]
        const target = joints[id] ?? status?.manual_arm_targets_rad?.[id]
        const [lower, upper] = settings?.joint_limits_rad?.[id] ?? [q, q]
        const slider = Math.max(lower, Math.min(upper, target ?? actual ?? q))
        return <label className="manual-joint" key={id}>
          <span>{names[i]} <output>Actual {angle(actual)} · Target {angle(target)}</output></span>
          <input aria-label={g.label + ' ' + names[i]} type="range" min={lower} max={upper} step="any"
            style={{ '--range-progress': `${upper > lower ? 100 * (slider - lower) / (upper - lower) : 0}%` }}
            value={slider} onChange={e => updatePose({ [id]: Number(e.target.value) })} />
          {settings && <span className="mode-detail">{angle(lower)} <span>{angle(upper)}</span></span>}
        </label>
      })}
      <button className="button secondary" disabled={locked} onClick={() => {
        const pose = Object.fromEntries(g.values.map((q, i) => [g.start + i, q]))
        updatePose(pose)
      }}>Home · {g.label.toLowerCase()}</button>
    </fieldset>)}</div>
    <div className="arm-action-toolbar">
      <button className="button secondary" disabled={locked} onClick={() => updatePose(home)}>Home both arms</button>
      <button className="button secondary" disabled={busy || !(status?.manual_arm_active || holding.current)} onClick={() => send('stop')}>Stop / Release control</button>
    </div>
    <p className="mode-detail">The arms hold their targets until you release control or the connection expires.</p>
    <div className="gripper-workspace">
      <div className="gripper-controls">
        {grippers.map(gripper => {
          const value = opening[gripper.side]
          const measuredGripper = gripperState[gripper.side]
          return <div key={gripper.side}>
            <h3>{gripper.label} · ST3215 / ID {gripper.id}</h3>
            <label className="manual-joint">
              <span>Target opening <output>{value}%</output></span>
              <input aria-label={`${gripper.label} target opening`} type="range" min="0" max={gripper.max} step="1"
                disabled={busy} style={{ '--range-progress': `${100 * value / gripper.max}%` }} value={value}
                onChange={e => setOpening(current => ({ ...current, [gripper.side]: Number(e.target.value) }))} />
            </label>
            <p className="mode-detail">0% = closed; {gripper.max}% = maximum opening. Press Apply opening to move. Closing stops at the load limit.</p>
            <button className="button primary" disabled={busy} onClick={() => grip(gripper, 'set')}>Apply opening</button>
            <div className="arm-action-toolbar">{[['open', 'Open'], ['close', 'Close'], ['status', 'Read status']].map(([action, label]) =>
              <button key={action} className="button secondary" disabled={busy} onClick={() => grip(gripper, action)}>{label}</button>)}</div>
            {measuredGripper && <p className="mode-detail">Measured opening {measuredGripper.opening_percent}% · Position {measuredGripper.position} · Load {measuredGripper['load_%']}% · {measuredGripper.temp_C}°C · Error {measuredGripper.error}{measuredGripper.control ? ` · Control: ${measuredGripper.control === 'web' ? 'web panel' : 'Quest trigger'}` : ''}</p>}
          </div>
        })}
        <p className="mode-detail">During teleoperation these buttons go through the Quest session. A gripper stays where the panel put it until its Quest trigger moves.</p>
      </div>
      <div className="gripper-camera">
        <div className="gripper-camera-heading">
          <h3>Gripper camera</h3>
          <div className="gripper-camera-actions">
            <button type="button" className="button secondary" disabled={questUsesGripperCamera} onClick={() => {
              setCameraError(false)
              setCameraOpen(open => !open)
            }}>{cameraOpen ? 'Stop camera' : 'Start camera'}</button>
            <button type="button" className="button secondary" disabled={!cameraOpen}
              onClick={() => setCameraRotation(rotation => (rotation + 90) % 360)}>
              Rotate 90°
            </button>
          </div>
        </div>
        <div className="gripper-camera-view">
          {questUsesGripperCamera ? <p role="status">Gripper camera reserved for the Quest view.</p>
            : cameraOpen ? <img src={getGripperCameraUrl()} alt="Live view of the gripper"
            className={cameraRotation % 180 === 0 ? undefined : 'gripper-camera-portrait'}
            style={{ '--camera-rotation': `${cameraRotation}deg` }}
            onError={() => { setCameraOpen(false); setCameraError(true) }} />
            : <p role="status">{cameraError ? 'Camera unavailable. Check the connection or close the other viewer.' : 'Camera preview off'}</p>}
        </div>
      </div>
    </div>
    <p role="status">{message || status?.error || ''}</p>
  </section>
}
