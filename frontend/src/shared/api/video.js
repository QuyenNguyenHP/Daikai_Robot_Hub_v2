import { API_URL, request } from './client.js'

export const getVideoStreamStatus = () => request('/api/video-stream/status')

export function startVideoStream() {
  return request('/api/video-stream/start', {
    method: 'POST',
  })
}

export function getVideoStreamFeedUrl() {
  return `${API_URL}/api/video-stream/feed`
}

export function stopVideoStream() {
  return request('/api/video-stream/stop', { method: 'POST' })
}
