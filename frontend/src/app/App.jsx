import { lazy, Suspense, useCallback, useEffect, useState } from 'react'
import { AppHeader } from './AppHeader.jsx'
import { ConsolePage } from '../features/console/ConsolePage.jsx'
import { SystemServicesPage } from '../features/system-services/SystemServicesPage.jsx'
import { TeleoperationPage } from '../features/teleoperation/TeleoperationPage.jsx'
import { RobotNavigationPage } from '../features/robot-navigation/RobotNavigationPage.jsx'
import { getHealth } from '../shared/api/client.js'


const DevelopmentPage = lazy(() => import('../features/development/DevelopmentPage.jsx'))
const MonitorPage = lazy(() => import('../features/monitor/MonitorPage.jsx'))
const LidarSlamPage = lazy(() => import('../features/lidar-slam/LidarSlamPage.jsx'))

export default function App() {
  const [page, setPage] = useState('monitor')
  const [health, setHealth] = useState(null)
  const [connectionError, setConnectionError] = useState('')

  const refreshData = useCallback(async () => {
    try {
      const healthResult = await getHealth()
      setHealth(healthResult)
      setConnectionError('')
    } catch (error) {
      setHealth(null)
      setConnectionError(error.message)
    }
  }, [])

  useEffect(() => {
    refreshData()
    const timer = window.setInterval(refreshData, 5000)
    return () => window.clearInterval(timer)
  }, [refreshData])

  return (
    <div className="app-shell">
      <AppHeader currentPage={page} health={health} onNavigate={setPage} />
      <main className={page === 'monitor' ? 'monitor-main' : ''}>
        {connectionError && (
          <div className="connection-banner">
            Cannot reach the FastAPI backend: {connectionError}
          </div>
        )}
        {page === 'monitor' && <Suspense fallback={<p className="monitor-loading">Loading robot monitor…</p>}><MonitorPage /></Suspense>}
        {page === 'console' && <ConsolePage />}
        {page === 'teleoperation' && <TeleoperationPage />}
        {page === 'object-distance' && <RobotNavigationPage />}
        {page === 'lidar' && <Suspense fallback={<p>Loading lidar…</p>}><LidarSlamPage /></Suspense>}
        {page === 'development' && <Suspense fallback={<p>Loading development…</p>}><DevelopmentPage /></Suspense>}
        {page === 'services' && <SystemServicesPage />}
      </main>
      <footer>DAIKAI ROBOT HUB</footer>
    </div>
  )
}
