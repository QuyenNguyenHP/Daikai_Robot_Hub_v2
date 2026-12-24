import { useRos2Session } from '../../../shared/hooks/useRos2Session.js'
import { startRos2Camera, stopRos2Camera } from '../../../shared/api/camera.js'

export function Ros2CameraPanel() {
  const { status, online, error, locked, motion, run, external, setExternal, profile, setProfile } = useRos2Session({ cameraOnly: true })
  return (
    <section className="panel ros2-panel">
      <div className="panel-heading">
        <div><p className="eyebrow">CAMERA SERVICE</p><h2>RealSense · ROS2</h2></div>
        <span className={`status-pill ${online && status?.connected ? 'live' : ''}`}><i />{!online ? 'Offline' : status?.connected ? 'RGB live' : status?.running ? 'Waiting for camera' : 'Stopped'}</span>
      </div>
      <p className="mode-detail">One ROS2 camera supplies Console, depth monitoring and Robot Navigation. RGB + Depth offers 15 FPS or 30 FPS over USB 3. Hand Control uses RGB only at 30 FPS, without depth, infrared or point cloud. Stop camera consumers and the camera before changing mode.</p>
      <div className="ros2-controls">
        <label className="ros2-check"><input type="checkbox" checked={external} disabled={locked || status?.active} onChange={(e) => setExternal(e.target.checked)} />Use an existing ROS2 camera publisher</label>
        <label className="ros2-check">Camera mode <select value={profile} disabled={locked || status?.active || external} onChange={(e) => setProfile(e.target.value)}><option value="rgb_depth">RGB + Depth · 15 FPS</option><option value="rgb_depth_30">RGB + Depth · 30 FPS (USB 3)</option><option value="hand_rgb">Hand Control · RGB only · 30 FPS</option></select></label>
        {status?.active
          ? <button className="button secondary" disabled={locked || !status?.can_stop || motion?.running} onClick={() => run('stop-camera', stopRos2Camera)}>Stop ROS2 camera</button>
          : <button className="button primary" disabled={locked || status?.configured === false} onClick={() => run('camera', () => startRos2Camera(external, profile))}>Start ROS2 camera</button>}
      </div>
      {status?.users?.length > 0 && <p className="mode-detail">Camera in use: {status.users.join(', ')}. Stop these consumers before stopping the node.</p>}
      {(error || status?.error || motion?.error) && <p role="alert" className="error-message">{error || status?.error || motion?.error}</p>}
      <details className="ros2-topics"><summary>ROS2 topics · domain {status?.domain_id || '42'}</summary>
        <ul>{Object.entries(status?.topics || {}).map(([name, topic]) => <li key={name}><code>{topic}</code><span>{status?.streams?.[name]?.publishers || 0} publisher(s)</span></li>)}</ul>
        {status?.output?.length > 0 && <pre>{status.output.join('\n')}</pre>}
      </details>
    </section>
  )
}
