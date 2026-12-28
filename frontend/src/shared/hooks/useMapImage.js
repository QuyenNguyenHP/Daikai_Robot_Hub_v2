import { useEffect, useState } from 'react'
import { getLidarMapUrl } from '../api/lidar.js'

export function useMapImage(version) {
  const [image, setImage] = useState(null)
  useEffect(() => {
    if (!version) {
      setImage(null)
      return
    }
    const next = new Image()
    next.onload = () => setImage(next)
    next.src = getLidarMapUrl(version)
    return () => { next.onload = null }
  }, [version])
  return image
}
