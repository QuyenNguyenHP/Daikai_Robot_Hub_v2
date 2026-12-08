import { ManualArmPanel } from '../components/ManualArmPanel'
import { TeleoperationPanel } from '../components/TeleoperationPanel'


export function TeleoperationPage() {
  return (
    <div className="teleoperation-page">
      <TeleoperationPanel />
      <ManualArmPanel />
    </div>
  )
}
