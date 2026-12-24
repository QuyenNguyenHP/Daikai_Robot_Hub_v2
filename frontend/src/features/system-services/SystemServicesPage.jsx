import { Ros2CameraPanel } from './components/Ros2CameraPanel.jsx'
import { RobotServicesPanel } from './components/RobotServicesPanel.jsx'


export function SystemServicesPage() {
  return (
    <div className="system-services-page">
      <Ros2CameraPanel />
      <RobotServicesPanel />
    </div>
  )
}
