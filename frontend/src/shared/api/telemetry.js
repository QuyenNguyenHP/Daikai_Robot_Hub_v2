import { request, webSocketUrl } from './client.js'

export const getRobotBattery = () => request('/api/robot/battery')

export function getRobotBatteryWebSocketUrl() {
  return webSocketUrl('/api/robot/battery/ws')
}
export const getRobotIMUWebSocketUrl = () => webSocketUrl('/api/robot/imu/ws')
