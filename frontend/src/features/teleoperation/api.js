import { API_URL, request } from '../../shared/api/client.js'

export const getTeleoperationStatus = () => request('/api/robot/teleoperation/status')

export function startTeleoperation(inputMode, cameras) {
  return request('/api/robot/teleoperation/start', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ input_mode: inputMode, cameras }),
  })
}

export function startTeleoperationTracking() {
  return request('/api/robot/teleoperation/tracking/start', { method: 'POST' })
}

export function stopTeleoperation() {
  return request('/api/robot/teleoperation/stop', { method: 'POST' })
}
export const getGripperCameraUrl = () => `${API_URL}/api/robot/gripper/camera`
