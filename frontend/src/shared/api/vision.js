import { API_URL, request, webSocketUrl } from './client.js'

export const getRobotStereoStatus = () => request('/api/robot/stereo/status')

export function getRobotStereoWebSocketUrl() {
  return webSocketUrl('/api/robot/stereo/ws')
}

export const startRobotStereo = () => (
  request('/api/robot/stereo/start', { method: 'POST' })
)

export const stopRobotStereo = () => (
  request('/api/robot/stereo/stop', { method: 'POST', timeoutMs: 8000 })
)

export const startRobotStereoView = (view) => (
  request(`/api/robot/stereo/start/${view}`, { method: 'POST' })
)

export const stopRobotStereoView = (view) => (
  request(`/api/robot/stereo/stop/${view}`, { method: 'POST', timeoutMs: 8000 })
)

export function setRobotStereoClasses(classes) {
  return request('/api/robot/stereo/classes', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ classes }),
  })
}

export const getRobotStereoStreamUrl = (view, version = 0) => (
  `${API_URL}/api/robot/stereo/stream/${view}?stream_version=${version}`
)
