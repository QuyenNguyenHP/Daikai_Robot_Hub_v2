import { useEffect, useRef, useState } from 'react'
import { getDevelopmentStatus, sendDevelopmentCommand } from './api.js'

export default function DevelopmentPage() {
  const [status, setStatus] = useState(null)
  const [error, setError] = useState('')
  const [busy, setBusy] = useState('')
  const [supported, setSupported] = useState(false)
  const pending = useRef(false)
  const locomotionDialog = useRef(null)
  const [confirmLocomotion, setConfirmLocomotion] = useState(false)
  useEffect(() => {
    if (confirmLocomotion) locomotionDialog.current?.showModal()
    else locomotionDialog.current?.close()
  }, [confirmLocomotion])
  useEffect(() => {
    let active = true
    let timer
    async function refresh() {
      try {
        const result = await getDevelopmentStatus()
        if (active && !pending.current) { setStatus(result); setError('') }
      } catch (e) {
        if (active && !pending.current) { setStatus(null); setError(e.message) }
      } finally {
        if (active) timer = window.setTimeout(refresh, 1500)
      }
    }
    refresh()
    return () => { active = false; window.clearTimeout(timer) }
  }, [])
  async function run(action) {
    if (pending.current) return
    pending.current = true
    setBusy(action)
    setError('')
    setStatus(null)
    try { setStatus(await sendDevelopmentCommand(action)) }
    catch (e) { setError(e.message) }
    finally { pending.current = false; setBusy('') }
  }
  const switches = status?.available_switches || []
  const blocked = !!busy || status?.busy || !status
  return <div className="development-page">
    <section className="panel">
      <p className="eyebrow">DEVELOPMENT</p>
      <h1>Development</h1>
      <p>Switch control between Unitree firmware and R1 Control.</p>
      <p className="development-status" role="status">Control: <strong>{status?.owner === 'r1_control' ? 'R1 Control' : status?.owner === 'firmware' ? 'Firmware' : 'Unconfirmed'}</strong> · State: {status?.state || 'UNKNOWN'}{status?.state_stale && ' (last known · awaiting confirmation)'}</p>
      {status?.state_error && <p role="status">FSM update unavailable: {status.state_error}</p>}
      <p>Support the robot with a gantry and put firmware in Zero Torque (FSM 0) before handing over. Keep the remote emergency stop ready.</p>
      <label><input type="checkbox" checked={supported} onChange={e => setSupported(e.target.checked)} /> Robot is supported and ready for handover</label>
      <p>Use R1 Control requires Firmware in Zero Torque (FSM 0). Return to Firmware requires R1 Control in Passive.</p>
      <div className="development-buttons">
        <button className="button primary" disabled={blocked || !supported || !switches.includes('r1_control')} onClick={() => run('r1_control')}>Use R1 Control</button>
        <button className="button primary" disabled={blocked || !supported || !switches.includes('firmware')} onClick={() => run('firmware')}>Return to Firmware</button>
      </div>
      {status && !status.binary_exists && !status.busy && <p>Build the R1 controller on the robot computer before switching.</p>}
      {busy && <p role="status">Waiting for confirmation: {busy}…</p>}
      {error && <p role="alert" className="error-message">{error}</p>}
    </section>
    <section className="panel">
      <h2>Controller actions</h2>
      <p>Enter Stand, then Locomotion before selecting a motion. Actions unlock when R1 Control ownership and the required state are confirmed.</p>
      <div className="development-buttons">
        {[['passive', 'Passive'], ['stand', 'Stand'], ['velocity', 'Locomotion'], ['one_leg', 'Stand on one leg'], ['sit_down', 'Sit down on a chair'], ['stand_up', 'Stand up from a chair'], ['crouch_walk', 'Crouch Walk'], ['exercise', 'Arm exercise']].map(([action, label]) =>
          <button className={`button ${action === 'passive' ? 'danger' : 'primary'}`} key={action} disabled={blocked || !status?.available_actions?.includes(action)} onClick={() => action === 'velocity' ? setConfirmLocomotion(true) : run(action)}>{label}</button>)}
      </div>
      <p>Passive is available from Stand (FixStand). Return to Stand before selecting Passive.</p>
      <p>Crouch Walk requires clear space in front of the robot. Passive returns to damping without releasing R1 Control.</p>
      <p>Arm exercise (18 seconds): the arms swing fast. Keep people and objects at least 1 m away on all sides. It ends in Locomotion by itself. To abort, press LT + B on the remote (Passive): the robot goes limp, so keep it on the gantry.</p>
      <p>Sit down on a chair: put a 30 cm high chair behind the standing robot, its front edge 15 cm behind the hips. The robot stays seated until you select Stand up from a chair, which ends in Locomotion. To abort while sitting down, seated or standing up, press LT + B on the remote (Passive).</p>
    </section>
    <dialog ref={locomotionDialog} className="control-dialog development-dialog" onCancel={() => setConfirmLocomotion(false)} onClose={() => setConfirmLocomotion(false)} aria-labelledby="locomotion-warning-title">
      <p className="eyebrow">LOCOMOTION</p>
      <h3 id="locomotion-warning-title">Đặt robot xuống mặt đất</h3>
      <p>Hãy đặt robot xuống mặt đất, bảo đảm hai chân tiếp xúc chắc chắn với sàn trước khi chọn OK để bật Locomotion.</p>
      <div className="control-dialog-actions">
        <button className="button secondary" autoFocus onClick={() => setConfirmLocomotion(false)}>Hủy</button>
        <button className="button primary" disabled={blocked || !status?.available_actions?.includes('velocity')} onClick={() => { setConfirmLocomotion(false); run('velocity') }}>OK</button>
      </div>
    </dialog>
  </div>
}
