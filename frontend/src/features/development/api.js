import { request } from '../../shared/api/client.js'

export const getDevelopmentStatus = () => request('/api/development/status')
export const sendDevelopmentCommand = (action) => request('/api/development/control', {
  method: 'POST', headers: { 'Content-Type': 'application/json' },
  body: JSON.stringify({ action }), timeoutMs: 60000,
})
