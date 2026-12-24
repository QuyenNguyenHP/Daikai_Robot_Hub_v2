export const API_URL = (import.meta.env?.VITE_API_URL || window.location.origin).replace(/\/$/, '')
const WS_BASE_URL = (
  import.meta.env?.VITE_WS_URL
  || (import.meta.env?.DEV
    ? `${window.location.protocol}//${window.location.hostname}:8010`
    : API_URL)
).replace(/\/$/, '')

export function webSocketUrl(path) {
  const url = new URL(path, WS_BASE_URL)
  url.protocol = url.protocol === 'https:' ? 'wss:' : 'ws:'
  return url.toString()
}

export async function request(path, options = {}) {
  const { timeoutMs = 30000, ...fetchOptions } = options
  const controller = new AbortController()
  const timer = setTimeout(() => controller.abort(), timeoutMs)
  try {
    const response = await fetch(`${API_URL}${path}`, { ...fetchOptions, signal: controller.signal })
    const payload = await response.json().catch((error) => {
      if (controller.signal.aborted) throw error
      return {}
    })
    if (!response.ok) {
      const detail = payload.detail
      const message = typeof detail === 'string'
        ? detail
        : Array.isArray(detail)
          ? detail.map((issue) => {
            const field = (issue.loc || []).filter((part) => part !== 'body').join('.')
            return `${field || 'Request'}: ${issue.msg || 'Invalid value'}`
          }).join('; ') || `Request failed (${response.status})`
          : detail?.message || `Request failed (${response.status})`
      throw new Error(message)
    }
    return payload
  } catch (error) {
    if (controller.signal.aborted) {
      throw new Error('No response from backend. The action may still be pending; check the live status before retrying.')
    }
    throw error
  } finally {
    clearTimeout(timer)
  }
}

export const getHealth = () => request('/api/health')

export const rosPost = (path, body = {}) => request(path, {
  method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body),
})
