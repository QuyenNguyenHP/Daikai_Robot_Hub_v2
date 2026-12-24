import { request, webSocketUrl, rosPost } from './client.js'

export const getRobotControlStatus = () => request('/api/robot/control/status')

export function getRobotControlStatusWebSocketUrl() {
  return webSocketUrl('/api/robot/control/status/ws')
}
export const getRobotMode = () => request('/api/robot/mode')

export function getRobotModeWebSocketUrl() {
  return webSocketUrl('/api/robot/mode/ws')
}

export function controlRobot(action, options = {}) {
  return request('/api/robot/control', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ action, ...options }),
  })
}
export const getRobotArmActions = () => request('/api/robot/arm-actions')

export const executeRobotArmAction = (actionId) => request('/api/robot/arm-actions/execute', {
  method: 'POST',
  headers: { 'Content-Type': 'application/json' },
  body: JSON.stringify({ action_id: actionId }),
})
export const getManualArmSettings = () => request('/api/robot/manual-arm/settings')
export const manualArmCommand = (action, joints = {}, speed_deg_s) => rosPost('/api/robot/manual-arm', { action, joints, speed_deg_s })
export const gripperCommand = (action, opening_percent, side = 'right') => rosPost('/api/robot/gripper', { action, opening_percent, side })
