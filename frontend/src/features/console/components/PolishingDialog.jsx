import { useState } from 'react'
import SliderSizes from '../../../shared/components/SliderSizes.jsx'

export function PolishingDialog({ open, onClose, status, busyAction, polishingReady, send }) {
  const [polishingArm, setPolishingArm] = useState('right')
  const [polishingSpeed, setPolishingSpeed] = useState(120)
  const [polishingHold, setPolishingHold] = useState(0.05)
  const polishingActive = Boolean(status?.polishing_active)
  if (!open) return null

  const togglePolishing = () => {
    if (polishingActive) {
      void send('crankshaft_stop')
      return
    }
    void send('crankshaft_start', {
      arm: polishingArm,
      speed_deg_s: Number(polishingSpeed),
      hold_seconds: Number(polishingHold),
    })
  }

  return (
    <div className="control-dialog-backdrop" role="presentation">
      <div
        className="control-dialog polishing-dialog"
        role="dialog"
        aria-modal="true"
        aria-labelledby="polishing-dialog-title"
      >
        <p className="eyebrow">ARM ACTION</p>
        <h3 id="polishing-dialog-title">Crankshaft polishing</h3>
        <p>
          Select the working hand, movement speed, and hold time at each end pose.
        </p>

        <div className="polishing-options" aria-disabled={polishingActive}>
          <label>
            <span>Hands</span>
            <select
              value={polishingArm}
              disabled={polishingActive || Boolean(busyAction)}
              onChange={(event) => setPolishingArm(event.target.value)}
            >
              <option value="left">Left</option>
              <option value="right">Right</option>
              <option value="both">Both</option>
            </select>
          </label>
          <label>
            <span>Speed <strong>{polishingSpeed}°/s</strong></span>
            <SliderSizes
              ariaLabel="Polishing speed"
              min={100}
              max={150}
              step={5}
              value={Number(polishingSpeed)}
              disabled={polishingActive || Boolean(busyAction)}
              onChange={setPolishingSpeed}
            />
          </label>
          <label>
            <span>Hold time <strong>{Number(polishingHold).toFixed(2)} s</strong></span>
            <SliderSizes
              ariaLabel="Polishing hold time"
              min={0.05}
              max={0.5}
              step={0.05}
              value={Number(polishingHold)}
              disabled={polishingActive || Boolean(busyAction)}
              onChange={setPolishingHold}
            />
          </label>
        </div>

        {polishingActive && (
          <p className="polishing-running-detail">
            Running with {status.polishing_arm} hand(s) at{' '}
            {status.polishing_speed_deg_s}°/s with a{' '}
            {status.polishing_hold_seconds} s hold.
          </p>
        )}
        <p className="polishing-note">
          Left mirrors the recorded right-hand trajectory. Both moves the two
          arms together.
        </p>

        <div className="control-dialog-actions">
          <button
            type="button"
            className="button secondary"
            disabled={Boolean(busyAction)}
            onClick={onClose}
          >
            Close
          </button>
          <button
            type="button"
            className={`button ${polishingActive ? 'danger' : 'primary'}`}
            disabled={Boolean(busyAction) || (!polishingActive && !polishingReady)}
            onClick={togglePolishing}
          >
            {busyAction === 'crankshaft_start'
              ? 'Starting…'
              : busyAction === 'crankshaft_stop'
                ? 'Stopping…'
                : polishingActive
                  ? 'Stop polishing'
                  : 'Start polishing'}
          </button>
        </div>
      </div>
    </div>
  )
}
