import { request, webSocketUrl } from '../../shared/api/client.js'

export const getRobotAutoWalkStatus = () => request('/api/robot/auto-walk/status')

export function getRobotAutoWalkWebSocketUrl() {
  return webSocketUrl('/api/robot/auto-walk/ws')
}

export function startRobotAutoWalk(settings) {
  return request('/api/robot/auto-walk/start', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify(settings),
  })
}

export const stopRobotAutoWalk = () => (
  request('/api/robot/auto-walk/stop', { method: 'POST', timeoutMs: 8000 })
)
