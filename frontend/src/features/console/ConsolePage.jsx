import { getRobotControlStatusWebSocketUrl } from '../../shared/api/control.js'
import { useStatusSocket } from '../../shared/hooks/useStatusSocket.js'
import { TextToSpeechPanel } from './components/TextToSpeechPanel.jsx'
import { RobotActionsPanel } from './components/RobotActionsPanel.jsx'
import { RobotSpeechPanel } from './components/RobotSpeechPanel.jsx'
import { RobotControlPanel } from './components/RobotControlPanel.jsx'
import { RobotLedPanel } from './components/RobotLedPanel.jsx'
import { VideoStreamingPanel } from './components/VideoStreamingPanel.jsx'

const ROBOT_CONVERSATION_ENABLED =
  import.meta.env.VITE_ENABLE_ROBOT_CONVERSATION === 'true'

export function ConsolePage() {
  const control = useStatusSocket(getRobotControlStatusWebSocketUrl)
  return (
    <div className="first-page">
      <section className="workspace-grid">
        <div className="console-column">
          <VideoStreamingPanel />
          {ROBOT_CONVERSATION_ENABLED && <RobotSpeechPanel />}
          <TextToSpeechPanel />
          <RobotLedPanel />
        </div>
        <div className="console-column">
          <RobotControlPanel {...control} />
          <RobotActionsPanel {...control} />
        </div>
      </section>
    </div>
  )
}
