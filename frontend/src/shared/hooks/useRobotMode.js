import { getRobotModeWebSocketUrl } from '../api/control.js'
import { useStatusSocket } from './useStatusSocket.js'

export function useRobotMode() {
  const { status, online, error } = useStatusSocket(getRobotModeWebSocketUrl, { checkPayload: true })
  // Preserve the existing Stop button during reconnect. Only live messages supply mode.
  return { mode: online ? status : null, modeError: error, lastModeForStop: status }
}
