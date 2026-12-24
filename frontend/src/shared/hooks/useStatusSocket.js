import { useEffect, useState } from 'react'

// For read-only snapshots only. Motion leases and heartbeats stay with their owner.
export function useStatusSocket(urlForStatus, { checkPayload = false } = {}) {
  const [status, setStatus] = useState(null)
  const [online, setOnline] = useState(false)
  const [error, setError] = useState('')

  useEffect(() => {
    let active = true
    let socket
    let retry
    let delay = 1000
    const connect = () => {
      socket = new WebSocket(urlForStatus())
      socket.onopen = () => { delay = 1000 }
      socket.onmessage = (event) => {
        if (!active) return
        try {
          const snapshot = JSON.parse(event.data)
          if (checkPayload && snapshot?.error) {
            setError(snapshot.error)
            setOnline(false)
            return
          }
          setStatus(snapshot)
          setOnline(true)
          setError('')
        } catch {
          setOnline(false)
          setError('The status update could not be decoded.')
        }
      }
      socket.onclose = () => {
        if (!active) return
        setOnline(false)
        setError('Status connection lost. Reconnecting…')
        retry = window.setTimeout(connect, delay)
        delay = Math.min(delay * 2, 5000)
      }
    }
    connect()
    return () => {
      active = false
      window.clearTimeout(retry)
      if (socket?.readyState < WebSocket.CLOSING) socket.close()
    }
  }, [urlForStatus, checkPayload])

  return { status, setStatus, online, error }
}
