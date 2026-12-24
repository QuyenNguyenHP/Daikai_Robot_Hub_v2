import { request } from '../../shared/api/client.js'

export function speakOnRobot(text, options = {}) {
  return request('/api/robot/speak', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ text, ...options }),
  })
}

export const getRobotVoiceChatStatus = () => request('/api/robot/voice-chat/status')

export function sendRobotTextMessage(messages) {
  return request('/api/robot/text-chat', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ messages }),
  })
}

export function sendRobotVoiceMessage(audio, sessionId) {
  return request('/api/robot/voice-chat', {
    method: 'POST',
    headers: {
      'Content-Type': audio.type || 'application/octet-stream',
      'X-Voice-Session': sessionId,
    },
    body: audio,
  })
}

export function setRobotLed(red, green, blue, keepOn = false) {
  return request('/api/robot/led', {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: JSON.stringify({ red, green, blue, keep_on: keepOn }),
  })
}
export const getRobotSpeechStatus = () => request('/api/robot/speech/status')
export const getEnrolledPeople = () => request('/api/vision/people')
export function enrollFace(name, files) {
  const body = new FormData()
  body.append('name', name)
  files.forEach((file) => body.append('images', file))
  return request('/api/vision/enroll', { method: 'POST', body })
}
