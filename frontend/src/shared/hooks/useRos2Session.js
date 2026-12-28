import { useEffect, useState } from 'react'
import { getRos2WebSocketUrl } from '../api/camera.js'
import { useStatusSocket } from './useStatusSocket.js'

// Shared D415 camera node: live status and one start/stop request at a time.
export function useRos2Session() {
  const { status, setStatus, online, error: socketError } = useStatusSocket(getRos2WebSocketUrl)
  const [busy, setBusy] = useState('')
  const [requestError, setRequestError] = useState('')
  const [external, setExternal] = useState(false)
  const [profile, setProfile] = useState('rgb_depth')

  useEffect(() => {
    if (!status?.active) return
    setExternal(status.external_camera)
    setProfile(status.camera_profile || 'rgb_depth')
  }, [status?.active, status?.external_camera, status?.camera_profile])

  const run = async (name, action) => {
    setBusy(name)
    setRequestError('')
    try { setStatus(await action()) }
    catch (failure) { setRequestError(failure.message) }
    finally { setBusy('') }
  }
  return { status, online, busy, error: requestError || socketError, locked: Boolean(busy) || !online, run, external, setExternal, profile, setProfile }
}
