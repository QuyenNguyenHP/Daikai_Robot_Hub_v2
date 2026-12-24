import { useState } from 'react'
import { ManualArmPanel } from './components/ManualArmPanel.jsx'
import { TeleoperationPanel } from './components/TeleoperationPanel.jsx'


export function TeleoperationPage() {
  const [questUsesGripperCamera, setQuestUsesGripperCamera] = useState(false)
  return (
    <div className="teleoperation-page">
      <TeleoperationPanel onGripperCameraUse={setQuestUsesGripperCamera} />
      <ManualArmPanel questUsesGripperCamera={questUsesGripperCamera} />
    </div>
  )
}
