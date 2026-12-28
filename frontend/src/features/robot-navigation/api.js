import { API_URL } from '../../shared/api/client.js'
import { jsonPost } from '../../shared/api/lidar.js'

export const setLidarInitialPose = (pose) => jsonPost('/api/robot/lidar/initial-pose', pose)
export const autoLocalizeLidar = () => jsonPost('/api/robot/lidar/auto-localize', undefined, 45000)
export const startNavigation = (goal) => jsonPost('/api/robot/navigation/start', goal)
export const checkPath = (path) => jsonPost('/api/robot/navigation/path/check', path)
export const startPath = (path) => jsonPost('/api/robot/navigation/path/start', path)
export const navigationHeartbeat = (token) => jsonPost('/api/robot/navigation/heartbeat', { lease_token: token }, 3000)
export const stopNavigation = () => jsonPost('/api/robot/navigation/stop', undefined, 8000)
export const leaveNavigation = () => fetch(`${API_URL}/api/robot/navigation/stop`, { method: 'POST', keepalive: true })

// D415 obstacle detection
export const getDepthPictureUrl = (name, version) => `${API_URL}/api/robot/navigation/${name}.jpg?v=${version}`
export const calibrateDepth = () => jsonPost('/api/robot/navigation/depth/calibrate')
export const setDepthForward = (forward) => jsonPost('/api/robot/navigation/depth/mount', { forward_m: forward })
