import { API_URL, request, webSocketUrl } from './client.js'

// ROS2 lidar, SLAM (slam_toolbox) and maps. Goals and paths: features/robot-navigation/api.js
export const jsonPost = (path, body, timeoutMs = 20000) => request(path, {
  method: 'POST', timeoutMs,
  ...(body === undefined ? {} : { headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) }),
})
export const getLidarWebSocketUrl = () => webSocketUrl('/api/robot/lidar/ws')
export const getLidarMapUrl = (version = 0) => `${API_URL}/api/robot/lidar/map.png?v=${version}`
export const getLowObstacles = () => request('/api/robot/lidar/low-obstacles', { timeoutMs: 10000 })
export const startLidar = () => jsonPost('/api/robot/lidar/start', undefined, 30000)
export const stopLidar = () => jsonPost('/api/robot/lidar/stop', undefined, 30000)
export const setLidarMode = (mode, mapName = null, initial = {}) => jsonPost('/api/robot/lidar/mode', {
  mode, map_name: mapName, initial_x: initial.x || 0, initial_y: initial.y || 0, initial_yaw: initial.yaw || 0,
}, 40000)
export const saveLidarMap = (name) => jsonPost('/api/robot/lidar/maps/save', { name })
export const getLidarMapDetail = (name) => request(`/api/robot/lidar/maps/${encodeURIComponent(name)}`, { timeoutMs: 30000 })
export const saveLidarMapAs = (name, newName, pixels, zones, lowObstacles) => jsonPost(`/api/robot/lidar/maps/${encodeURIComponent(name)}/save-as`, { new_name: newName, pixels, zones, low_obstacles: lowObstacles }, 60000)
export const setLidarMapZones = (name, zones) => request(`/api/robot/lidar/maps/${encodeURIComponent(name)}/zones`, {
  method: 'PUT', timeoutMs: 20000, headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ zones }),
})
export const setLidarMapLowObstacles = (name, lowObstacles) => request(`/api/robot/lidar/maps/${encodeURIComponent(name)}/low-obstacles`, {
  method: 'PUT', timeoutMs: 30000, headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ low_obstacles: lowObstacles }),
})
export const deleteLidarMap = (name) => request(`/api/robot/lidar/maps/${encodeURIComponent(name)}`, { method: 'DELETE', timeoutMs: 20000 })
export const setLidarGate = (settings) => jsonPost('/api/robot/lidar/gate', settings)
