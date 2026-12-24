import { useRobotMode } from '../../../shared/hooks/useRobotMode.js'
import { HudIcon } from '../../../shared/components/HudIcon.jsx'
import { useRef, useState } from 'react'
import { controlRobot } from '../../../shared/api/control.js'
import { PolishingDialog } from './PolishingDialog.jsx'


const MOVEMENT_BUTTONS = [
  ['turn_left', 'turnLeft', 'Turn left'],
  ['forward', 'up', 'Forward'],
  ['turn_right', 'turnRight', 'Turn right'],
  ['left', 'left', 'Move left'],
  ['stop', 'stop', 'Stop'],
  ['right', 'right', 'Move right'],
  [null, '', ''],
  ['backward', 'down', 'Backward'],
  [null, '', ''],
]
const MOVEMENT_ACTIONS = new Set(
  MOVEMENT_BUTTONS.filter(([action]) => action).map(([action]) => action),
)

export function RobotControlPanel({ status, setStatus }) {
  const { mode, modeError, lastModeForStop } = useRobotMode()
  const [busyAction, setBusyAction] = useState('')
  const [confirmEnable, setConfirmEnable] = useState(false)
  const [confirmStance, setConfirmStance] = useState(false)
  const [controlError, setControlError] = useState('')
  const [controlLocked, setControlLocked] = useState(false)
  const [showPolishingDialog, setShowPolishingDialog] = useState(false)
  const requestInFlight = useRef(false)

  const send = async (action, options = {}) => {
    if (requestInFlight.current) return
    requestInFlight.current = true
    setBusyAction(action)
    setControlError('')
    try {
      const result = await controlRobot(action, options)
      setStatus(result)
      if (action === 'enable') setControlLocked(false)
    } catch (error) {
      setControlError(error.message)
    } finally {
      requestInFlight.current = false
      setBusyAction('')
    }
  }

  const configured = Boolean(status?.configured)
  const isZeroTorqueMode = mode?.fsm_id === 0
  const isStanceMode = mode?.fsm_id === 4
  const isLocomotionMode = [811, 816].includes(mode?.fsm_id)
  const locomotionActive = isLocomotionMode && !controlLocked
  const canToggleStanceMode = isZeroTorqueMode || isStanceMode || isLocomotionMode
  const stanceModeAction = isStanceMode ? 'zero_torque' : 'stance'
  const armActionCoolingDown = (status?.arm_action_cooldown_seconds || 0) > 0
  const canStop = configured && !controlLocked && [811, 816].includes(lastModeForStop?.fsm_id)
  const commandDisabled = !configured || !locomotionActive || Boolean(busyAction) || status?.busy || armActionCoolingDown
  const polishingActive = Boolean(status?.polishing_active)
  const polishingReady = mode?.fsm_id === 811
  const actionUnavailable = !configured || Boolean(busyAction) || status?.busy || armActionCoolingDown || polishingActive
  const canLieToStand = [0, 1].includes(mode?.fsm_id)
  const canStandToLie = [811, 816].includes(mode?.fsm_id)

  const confirmLocomotion = () => {
    setConfirmEnable(false)
    void send('enable')
  }

  const sendModeAction = (action) => {
    void send(action)
  }

  const confirmStanceMode = () => {
    setConfirmStance(false)
    setControlLocked(true)
    void send('stance')
  }

  const toggleStanceMode = () => {
    if (isLocomotionMode) {
      setConfirmStance(true)
      return
    }
    sendModeAction(stanceModeAction)
  }

  return (
    <section className="panel robot-control-panel">
      <div className="control-title-row">
        <div>
          <p className="eyebrow">ROBOT CONTROL</p>
          <h2>Robot controls</h2>
        </div>
        <span className={`status-pill ${locomotionActive ? 'live' : ''}`}>
          <i /> {locomotionActive ? 'Enabled' : 'Locked'}
        </span>
      </div>

      <p className="control-safety">
        Use only in a clear, flat area. Each movement command lasts one second.
      </p>

      <div className="robot-mode">
        <span>FSM MODE</span>
        <strong>{mode?.display || (modeError ? 'Unavailable' : 'Checking…')}</strong>
      </div>

      <div className="control-mode-actions">
        <button
          type="button"
          className="button secondary"
          disabled={!configured || Boolean(busyAction) || !canToggleStanceMode}
          onClick={toggleStanceMode}
        >
          {busyAction === 'stance'
            ? 'Entering stance…'
            : busyAction === 'zero_torque'
              ? 'Entering zero torque…'
              : isStanceMode
                ? 'Enter zero torque mode'
                : 'Enter stance mode'}
        </button>
        <button
          type="button"
          className="button primary"
          disabled={
            !configured
            || Boolean(busyAction)
            || locomotionActive
            || !isStanceMode
          }
          onClick={() => setConfirmEnable(true)}
        >
          {busyAction === 'enable' ? 'Enabling…' : 'Enable locomotion'}
        </button>
      </div>

      <div className="robot-control-group">
        <h3>Moving</h3>
        <div className="movement-pad">
          {MOVEMENT_BUTTONS.map(([action, symbol, label], index) => (
            action ? (
              <button
                type="button"
                className={`movement-button ${action === 'stop' ? 'stop' : ''}`}
                key={action}
                disabled={action === 'stop' ? !canStop || Boolean(busyAction) : commandDisabled}
                onClick={() => send(action)}
                title={label}
                aria-label={label}
                aria-busy={busyAction === action}
              >
                <strong><HudIcon name={symbol} /></strong>
                <span>{busyAction === action ? 'Sending…' : label}</span>
              </button>
            ) : <span key={`moving-empty-${index}`} />
          ))}
        </div>
      </div>

      <div className="robot-control-group">
        <h3>Actions</h3>
        <div className="robot-action-buttons">
          <button
            type="button"
            className={`button ${polishingActive ? 'danger' : 'secondary'}`}
            disabled={!configured || Boolean(busyAction) || (armActionCoolingDown && !polishingActive) || (!polishingReady && !polishingActive)}
            onClick={() => setShowPolishingDialog(true)}
          >
            {polishingActive ? 'Crankshaft running' : 'Crankshaft polishing'}
          </button>
          <button
            type="button"
            className="button secondary"
            disabled={actionUnavailable || !canLieToStand}
            onClick={() => send('lie_to_stand')}
            title="Available in zero torque or damping mode (FSM 0 or 1)"
          >
            {busyAction === 'lie_to_stand' ? 'Starting…' : 'Lie to stand'}
          </button>
          <button
            type="button"
            className="button secondary"
            disabled={actionUnavailable || !canStandToLie}
            onClick={() => send('stand_to_lie')}
            title="Available in locomotion mode (FSM 811 or 816)"
          >
            {busyAction === 'stand_to_lie' ? 'Starting…' : 'Stand to lie'}
          </button>
        </div>
        <p className="mode-detail">
          Lie to stand requires FSM 0 or 1. Stand to lie requires FSM 811 or 816.
        </p>

        {polishingActive && (
          <p className="mode-detail">
            Polishing with {status.polishing_arm} hand(s) at{' '}
            {status.polishing_speed_deg_s}°/s, holding {status.polishing_hold_seconds} s.
          </p>
        )}
        {!polishingActive && isLocomotionMode && !polishingReady && (
          <p className="mode-detail">Crankshaft polishing requires locomotion FSM 811.</p>
        )}
        <p className="mode-detail">
          Open Crankshaft polishing to view its settings or stop the action.
        </p>
      </div>

      <PolishingDialog
        open={showPolishingDialog}
        onClose={() => setShowPolishingDialog(false)}
        status={status}
        busyAction={busyAction}
        polishingReady={polishingReady}
        send={send}
      />

      {!configured && (
        <p className="battery-detail">Robot network is not configured.</p>
      )}
      {modeError && configured && (
        <p className="mode-detail">{modeError}</p>
      )}
      {controlError && <p className="error-message">{controlError}</p>}
      {confirmStance && (
        <div className="control-dialog-backdrop" role="presentation">
          <div
            className="control-dialog"
            role="dialog"
            aria-modal="true"
            aria-labelledby="stance-warning-title"
          >
            <p className="eyebrow">SAFETY WARNING</p>
            <h3 id="stance-warning-title">
              Please support the robot before turning to stance mode.
            </h3>
            <p>
              The robot may lose active balance while switching out of locomotion.
            </p>
            <div className="control-dialog-actions">
              <button
                type="button"
                className="button secondary"
                onClick={() => setConfirmStance(false)}
              >
                Cancel
              </button>
              <button
                type="button"
                className="button primary"
                onClick={confirmStanceMode}
              >
                Enter stance mode
              </button>
            </div>
          </div>
        </div>
      )}
      {confirmEnable && (
        <div className="control-dialog-backdrop" role="presentation">
          <div
            className="control-dialog"
            role="dialog"
            aria-modal="true"
            aria-labelledby="control-warning-title"
          >
            <p className="eyebrow">SAFETY WARNING</p>
            <h3 id="control-warning-title">
              Please make sure the robot is standing on clear ground.
            </h3>
            <p>
              Enabling locomotion allows the robot to move immediately when a
              direction button is pressed.
            </p>
            <div className="control-dialog-actions">
              <button
                type="button"
                className="button secondary"
                onClick={() => setConfirmEnable(false)}
              >
                Cancel
              </button>
              <button
                type="button"
                className="button primary"
                onClick={confirmLocomotion}
              >
                Sure, let&apos;s start
              </button>
            </div>
          </div>
        </div>
      )}
    </section>
  )
}
