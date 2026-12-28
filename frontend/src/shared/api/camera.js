import { API_URL, request, webSocketUrl, rosPost } from './client.js'

export const getRos2WebSocketUrl = () => webSocketUrl('/api/robot/ros2/ws')
export const startRos2Camera = (externalCamera, profile = 'rgb_depth') => rosPost('/api/robot/ros2/start', { external_camera: externalCamera, profile })
export const stopRos2Camera = () => rosPost('/api/robot/ros2/stop')
export const setRobotCameraSource = (source) => request(
  '/api/robot/stereo/camera-source', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ source }) },
)
