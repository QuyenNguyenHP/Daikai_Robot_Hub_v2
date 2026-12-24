import { API_URL, request, webSocketUrl } from '../../shared/api/client.js'

// ROS2 lidar, SLAM (slam_toolbox) and navigation (Nav2)
const jsonPost = (path, body, timeoutMs = 20000) => request(path, {
  method: 'POST', timeoutMs,
  ...(body === undefined ? {} : { headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) }),
})
export const getLidarWebSocketUrl = () => webSocketUrl('/api/robot/lidar/ws')
export const getLidarMapUrl = (version = 0) => `${API_URL}/api/robot/lidar/map.png?v=${version}`
export const startLidar = () => jsonPost('/api/robot/lidar/start', undefined, 30000)
export const stopLidar = () => jsonPost('/api/robot/lidar/stop', undefined, 30000)
export const setLidarMode = (mode, mapName = null, initial = {}) => jsonPost('/api/robot/lidar/mode', {
  mode, map_name: mapName, initial_x: initial.x || 0, initial_y: initial.y || 0, initial_yaw: initial.yaw || 0,
}, 40000)
export const saveLidarMap = (name) => jsonPost('/api/robot/lidar/maps/save', { name })
export const getLidarMapDetail = (name) => request(`/api/robot/lidar/maps/${encodeURIComponent(name)}`, { timeoutMs: 30000 })
export const saveLidarMapAs = (name, newName, pixels, zones) => jsonPost(`/api/robot/lidar/maps/${encodeURIComponent(name)}/save-as`, { new_name: newName, pixels, zones }, 60000)
export const setLidarMapZones = (name, zones) => request(`/api/robot/lidar/maps/${encodeURIComponent(name)}/zones`, {
  method: 'PUT', timeoutMs: 20000, headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ zones }),
})
export const deleteLidarMap = (name) => request(`/api/robot/lidar/maps/${encodeURIComponent(name)}`, { method: 'DELETE', timeoutMs: 20000 })
export const setLidarGate = (settings) => jsonPost('/api/robot/lidar/gate', settings)
export const setLidarInitialPose = (pose) => jsonPost('/api/robot/lidar/initial-pose', pose)
export const autoLocalizeLidar = () => jsonPost('/api/robot/lidar/auto-localize', undefined, 45000)
export const startNavigation = (goal) => jsonPost('/api/robot/navigation/start', goal)
export const checkPath = (path) => jsonPost('/api/robot/navigation/path/check', path)
export const startPath = (path) => jsonPost('/api/robot/navigation/path/start', path)
export const navigationHeartbeat = (token) => jsonPost('/api/robot/navigation/heartbeat', { lease_token: token }, 3000)
export const stopNavigation = () => jsonPost('/api/robot/navigation/stop', undefined, 8000)
export const leaveNavigation = () => fetch(`${API_URL}/api/robot/navigation/stop`, { method: 'POST', keepalive: true })
