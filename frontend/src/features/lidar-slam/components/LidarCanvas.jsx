import { useEffect, useRef } from 'react'

const LOCAL_VIEW_M = 8

function transformPoint(pose, [x, y]) {
  const c = Math.cos(pose.yaw)
  const s = Math.sin(pose.yaw)
  return [pose.x + c * x - s * y, pose.y + s * x + c * y]
}

export function LidarCanvas({ status, mapImage, tool, pendingGoal, onPick }) {
  const canvasRef = useRef(null)
  const dragRef = useRef(null)
  const viewRef = useRef(null)
  const map = status?.map
  const pose = status?.pose
  const haveMap = Boolean(mapImage && map && status?.mode !== 'off')

  useEffect(() => {
    const canvas = canvasRef.current
    if (!canvas) return
    const rect = canvas.getBoundingClientRect()
    const ratio = window.devicePixelRatio || 1
    canvas.width = Math.round(rect.width * ratio)
    canvas.height = Math.round(rect.height * ratio)
    const ctx = canvas.getContext('2d')
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0)
    const width = rect.width
    const height = rect.height
    ctx.fillStyle = '#050b14'
    ctx.fillRect(0, 0, width, height)

    // World (map frame, metres) to canvas. Map view: north up. Local view: robot forward up.
    let toCanvas
    let scale
    if (haveMap) {
      const mw = map.width * map.resolution
      const mh = map.height * map.resolution
      scale = Math.min(width / mw, height / mh)
      const ox = (width - mw * scale) / 2
      const oy = (height - mh * scale) / 2
      toCanvas = ([x, y]) => [ox + (x - map.origin_x) * scale, oy + (mh - (y - map.origin_y)) * scale]
      ctx.imageSmoothingEnabled = false
      ctx.drawImage(mapImage, ox, oy, mw * scale, mh * scale)
      viewRef.current = { fromCanvas: (cx, cy) => [map.origin_x + (cx - ox) / scale, map.origin_y + mh - (cy - oy) / scale] }
    } else {
      scale = Math.min(width, height) / LOCAL_VIEW_M
      toCanvas = ([x, y]) => [width / 2 - y * scale, height / 2 - x * scale]
      viewRef.current = null
      ctx.strokeStyle = 'rgba(79,195,247,.12)'
      for (let r = 1; r <= LOCAL_VIEW_M / 2; r += 1) {
        ctx.beginPath()
        ctx.arc(width / 2, height / 2, r * scale, 0, Math.PI * 2)
        ctx.stroke()
      }
      // Gate corridors around the robot.
      const settings = status?.gate?.settings
      const directions = status?.gate?.directions
      if (settings) {
        const f = settings.footprint_front_m
        const b = settings.footprint_rear_m
        const w = settings.footprint_half_width_m
        const m = settings.margin_m
        const boxes = {
          front: [[f, w + m], [f + settings.front_stop_m, -(w + m)]],
          rear: [[-b, w + m], [-b - settings.rear_stop_m, -(w + m)]],
          left: [[f + m, w], [-b - m, w + settings.side_stop_m]],
          right: [[f + m, -w], [-b - m, -w - settings.side_stop_m]],
        }
        Object.entries(boxes).forEach(([name, [a, c]]) => {
          const [x1, y1] = toCanvas(a)
          const [x2, y2] = toCanvas(c)
          const blocked = directions?.[name]?.blocked
          ctx.fillStyle = blocked ? 'rgba(255,93,108,.28)' : 'rgba(61,220,151,.10)'
          ctx.strokeStyle = blocked ? 'rgba(255,93,108,.8)' : 'rgba(61,220,151,.4)'
          ctx.fillRect(Math.min(x1, x2), Math.min(y1, y2), Math.abs(x2 - x1), Math.abs(y2 - y1))
          ctx.strokeRect(Math.min(x1, x2), Math.min(y1, y2), Math.abs(x2 - x1), Math.abs(y2 - y1))
        })
        const [fx1, fy1] = toCanvas([f, w])
        const [fx2, fy2] = toCanvas([-b, -w])
        ctx.strokeStyle = '#4fc3f7'
        ctx.strokeRect(Math.min(fx1, fx2), Math.min(fy1, fy2), Math.abs(fx2 - fx1), Math.abs(fy2 - fy1))
      }
    }

    const robot = haveMap ? (pose && pose.age_s < 2 ? pose : null) : { x: 0, y: 0, yaw: 0 }
    // Scan points.
    if (robot && Array.isArray(status?.points)) {
      ctx.fillStyle = status?.gate?.fresh ? '#ff5d6c' : '#7f95b3'
      status.points.forEach((point) => {
        const [cx, cy] = toCanvas(haveMap ? transformPoint(robot, point) : point)
        ctx.fillRect(cx - 1.5, cy - 1.5, 3, 3)
      })
    }
    // Planned path.
    const plan = status?.navigation?.plan
    if (haveMap && plan?.length > 1) {
      ctx.strokeStyle = '#3ddc97'
      ctx.lineWidth = 2
      ctx.beginPath()
      plan.forEach((p, i) => { const [cx, cy] = toCanvas(p); i ? ctx.lineTo(cx, cy) : ctx.moveTo(cx, cy) })
      ctx.stroke()
      ctx.lineWidth = 1
    }
    const arrow = (x, y, yaw, color, size = 14) => {
      const [cx, cy] = toCanvas([x, y])
      const [tx, ty] = toCanvas([x + Math.cos(yaw) * size / scale, y + Math.sin(yaw) * size / scale])
      ctx.strokeStyle = color
      ctx.fillStyle = color
      ctx.lineWidth = 2
      ctx.beginPath(); ctx.arc(cx, cy, 5, 0, Math.PI * 2); ctx.fill()
      ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(tx, ty); ctx.stroke()
      ctx.lineWidth = 1
    }
    // Keep-out zones of the active navigation map.
    if (haveMap && Array.isArray(status?.zones)) {
      ctx.fillStyle = 'rgba(255,152,0,.28)'
      ctx.strokeStyle = '#ff9800'
      ctx.lineWidth = 2
      status.zones.forEach((zone) => {
        const [ax, ay] = toCanvas([zone.x0, zone.y1])
        const [bx, by] = toCanvas([zone.x1, zone.y0])
        ctx.fillRect(ax, ay, bx - ax, by - ay)
        ctx.strokeRect(ax, ay, bx - ax, by - ay)
      })
      ctx.lineWidth = 1
    }
    const goal = status?.navigation?.goal
    if (haveMap && goal) arrow(goal[0], goal[1], goal[2], '#ffb547')
    if (haveMap && pendingGoal) arrow(pendingGoal.x, pendingGoal.y, pendingGoal.yaw, pendingGoal.kind === 'pose' ? '#c792ea' : '#ffb547')
    if (robot) arrow(robot.x, robot.y, robot.yaw, '#4fc3f7', 18)
  }, [status, mapImage, haveMap, map, pose, pendingGoal])

  const point = (event) => {
    const view = viewRef.current
    if (!view) return null
    const rect = canvasRef.current.getBoundingClientRect()
    return view.fromCanvas(event.clientX - rect.left, event.clientY - rect.top)
  }
  const down = (event) => {
    if (!tool) return
    const p = point(event)
    if (p) dragRef.current = p
  }
  const up = (event) => {
    const start = dragRef.current
    dragRef.current = null
    const end = point(event)
    if (!start || !end) return
    const dx = end[0] - start[0]
    const dy = end[1] - start[1]
    // Drag to set heading; a plain click keeps the robot's current heading.
    const yaw = Math.hypot(dx, dy) > 0.1 ? Math.atan2(dy, dx) : (pose?.yaw || 0)
    onPick({ kind: tool, x: start[0], y: start[1], yaw })
  }

  return (
    <canvas ref={canvasRef} className={`lidar-canvas ${tool ? 'picking' : ''}`}
      onPointerDown={down} onPointerUp={up} aria-label="Lidar scan and map" />
  )
}
