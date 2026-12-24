import { request } from '../../shared/api/client.js'

export const getRobotServices = () => request('/api/robot/services')

export function switchRobotService(name, enabled) {
  return request('/api/robot/services/switch', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ name, enabled }),
  })
}
