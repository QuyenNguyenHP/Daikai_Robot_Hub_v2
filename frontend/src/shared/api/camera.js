import { API_URL, request, webSocketUrl, rosPost } from './client.js'

export const getRos2WebSocketUrl = () => webSocketUrl('/api/robot/ros2/ws')
export const getRos2GestureFeedUrl = (v = 0) => `${API_URL}/api/robot/ros2/gesture/feed?v=${v}`
export const startRos2Camera = (externalCamera, profile = 'rgb_depth') => rosPost('/api/robot/ros2/start', { external_camera: externalCamera, profile })
export const stopRos2Camera = () => rosPost('/api/robot/ros2/stop')
export const startRos2Recognition = () => rosPost('/api/robot/ros2/gesture/start')
export const stopRos2Recognition = () => rosPost('/api/robot/ros2/gesture/stop')
export const startGestureControl = (settings) => rosPost('/api/robot/gesture-control/start', settings)
export const gestureControlHeartbeat = (token) => rosPost('/api/robot/gesture-control/heartbeat', { lease_token: token })
export const stopGestureControl = () => rosPost('/api/robot/gesture-control/stop')
export const leaveGestureControl = () => fetch(`${API_URL}/api/robot/gesture-control/stop`, { method: 'POST', keepalive: true })
export const setRobotCameraSource = (source) => request(
  '/api/robot/stereo/camera-source', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ source }) },
)
export const enableHandControl = (settings) => rosPost('/api/robot/hand-control/enable', settings)
