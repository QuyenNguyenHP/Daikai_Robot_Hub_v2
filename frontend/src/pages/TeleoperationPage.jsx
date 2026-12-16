import { useState } from 'react'
import { ManualArmPanel } from '../components/ManualArmPanel'
import { TeleoperationPanel } from '../components/TeleoperationPanel'


export function TeleoperationPage() {
  const [questUsesGripperCamera, setQuestUsesGripperCamera] = useState(false)
  return (
    <div className="teleoperation-page">
      <TeleoperationPanel onGripperCameraUse={setQuestUsesGripperCamera} />
      <ManualArmPanel questUsesGripperCamera={questUsesGripperCamera} />
    </div>
  )
}
