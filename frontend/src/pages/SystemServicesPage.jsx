import { Ros2Panel } from '../components/Ros2Panel'
import { RobotServicesPanel } from '../components/RobotServicesPanel'


export function SystemServicesPage() {
  return (
    <div className="system-services-page">
      <Ros2Panel mode="camera" />
      <RobotServicesPanel />
    </div>
  )
}
