import { useEffect, useState } from 'react'
import { getLowObstacles } from '../api/lidar.js'

// Low obstacles of the map being made or in use, [x, y] in the map frame.
export function useLowObstacles(version) {
  const [points, setPoints] = useState([])
  useEffect(() => {
    if (!version) {
      setPoints([])
      return undefined
    }
    let current = true
    getLowObstacles().then((result) => { if (current) setPoints(result.points) }).catch(() => {})
    return () => { current = false }
  }, [version])
  return points
}
