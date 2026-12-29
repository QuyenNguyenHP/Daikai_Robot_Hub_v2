import { useEffect, useRef, useState } from 'react'
import { fitView, limitView, panView, toCanvasPoint, toMapPoint, zoomView } from '../utils/mapView.js'

const LOCAL_VIEW_M = 8
export const LOW_OBSTACLE_COLOR = '#8e5cf0'
const DRAG_PX = 8       // shorter drags count as a click
const ZOOM_STEP = 1.5
const ROBOT_VIEW_M = 8  // width of the map shown by the Robot button

function transformPoint(pose, [x, y]) {
  const c = Math.cos(pose.yaw)
  const s = Math.sin(pose.yaw)
  return [pose.x + c * x - s * y, pose.y + s * x + c * y]
}

export function LidarCanvas({ status, mapImage, lowObstacles, tool, pendingGoal, drawnPath, onPick }) {
  const canvasRef = useRef(null)
  const dragRef = useRef(null)
  const viewRef = useRef(null)
  const pointersRef = useRef(new Map())   // pointers that pan or pinch
  const [preview, setPreview] = useState(null)
  const [view, setView] = useState(null)  // null: the whole map
  const map = status?.map
  const pose = status?.pose
  const haveMap = Boolean(mapImage && map && status?.mode !== 'off')

  useEffect(() => setView(null), [status?.map_name, status?.mode])

  // Change the view with the size of the canvas and the newest map.
  const mapRef = useRef(null)
  mapRef.current = haveMap ? map : null
  const changeView = (change) => {
    const current = mapRef.current
    if (!current) return
    const { width, height } = canvasRef.current.getBoundingClientRect()
    setView((old) => change(limitView(old, current, width, height), current, width, height))
  }

  // React's wheel listener is passive: it cannot keep the page from scrolling.
  useEffect(() => {
    const canvas = canvasRef.current
    const zoomed = Boolean(view)
    const wheel = (event) => {
      if (!mapRef.current || !event.deltaY || (!zoomed && event.deltaY > 0 && !event.ctrlKey)) return
      event.preventDefault()
      const rect = canvas.getBoundingClientRect()
      const pixels = event.deltaY * (event.deltaMode === 1 ? 33 : event.deltaMode === 2 ? 100 : 1)
      const factor = Math.exp(-Math.max(-200, Math.min(200, pixels)) * (event.ctrlKey ? 0.01 : 0.002))
      changeView((old, current, w, h) => zoomView(old, current, w, h, factor, event.clientX - rect.left, event.clientY - rect.top))
    }
    canvas.addEventListener('wheel', wheel, { passive: false })
    return () => canvas.removeEventListener('wheel', wheel)
  }, [Boolean(view)])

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
      const shown = limitView(view, map, width, height) || fitView(map, width, height)
      scale = shown.scale
      toCanvas = (p) => toCanvasPoint(shown, width, height, p)
      const [ox, oy] = toCanvas([map.origin_x, map.origin_y + mh])
      ctx.imageSmoothingEnabled = false
      ctx.drawImage(mapImage, ox, oy, mw * scale, mh * scale)
      // Low obstacles recorded by the D415, one square per map cell.
      ctx.fillStyle = LOW_OBSTACLE_COLOR
      const size = Math.max(2, map.resolution * scale)
      lowObstacles?.forEach((p) => {
        const [cx, cy] = toCanvas(p)
        ctx.fillRect(cx - size / 2, cy - size / 2, size, size)
      })
      viewRef.current = { fromCanvas: (cx, cy) => toMapPoint(shown, width, height, cx, cy) }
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
          front: [[f, w], [f + settings.front_stop_m, -w]],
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
    // D415 obstacles, remembered after they leave the picture.
    if (robot && Array.isArray(status?.depth?.points)) {
      ctx.fillStyle = '#ffd54f'
      status.depth.points.forEach((point) => {
        const [cx, cy] = toCanvas(haveMap ? transformPoint(robot, point) : point)
        ctx.fillRect(cx - 2, cy - 2, 4, 4)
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
      const angle = Math.atan2(ty - cy, tx - cx)
      ctx.beginPath()
      ctx.moveTo(tx + Math.cos(angle) * 6, ty + Math.sin(angle) * 6)
      ctx.lineTo(tx + Math.cos(angle + 2.4) * 7, ty + Math.sin(angle + 2.4) * 7)
      ctx.lineTo(tx + Math.cos(angle - 2.4) * 7, ty + Math.sin(angle - 2.4) * 7)
      ctx.fill()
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
    const picked = preview || pendingGoal
    if (haveMap && goal && picked?.kind !== 'goal' && !drawnPath?.points.length) arrow(goal[0], goal[1], goal[2], '#ffb547')
    // Drawn path: dashed clicked points, solid path after the backend check.
    if (haveMap && drawnPath?.points.length) {
      const { points, check } = drawnPath
      const line = (list, color, width, dash = []) => {
        ctx.strokeStyle = color
        ctx.lineWidth = width
        ctx.setLineDash(dash)
        ctx.beginPath()
        list.forEach((p, i) => { const [cx, cy] = toCanvas(p); i ? ctx.lineTo(cx, cy) : ctx.moveTo(cx, cy) })
        ctx.stroke()
        ctx.setLineDash([])
        ctx.lineWidth = 1
      }
      line([...(robot ? [[robot.x, robot.y]] : []), ...points.map((p) => [p.x, p.y])], '#ffb547', 1.5, [5, 5])
      if (check?.ok) {
        line(check.poses, '#ffb547', 3)
        const [x, y, yaw] = check.poses[check.poses.length - 1]
        arrow(x, y, yaw, '#ffb547', 36)
      }
      points.forEach((p, i) => {
        const [cx, cy] = toCanvas([p.x, p.y])
        ctx.fillStyle = '#ffb547'
        ctx.beginPath(); ctx.arc(cx, cy, 7, 0, Math.PI * 2); ctx.fill()
        ctx.fillStyle = '#050b14'
        ctx.font = '10px sans-serif'
        ctx.textAlign = 'center'
        ctx.textBaseline = 'middle'
        ctx.fillText(String(i + 1), cx, cy)
      })
      const rings = check?.ok ? check.sharp_corners.map((c) => [c, '#ff9800']) : check?.at ? [[check.at, '#ff5d6c']] : []
      rings.forEach(([p, color]) => {
        const [cx, cy] = toCanvas(p)
        ctx.strokeStyle = color
        ctx.lineWidth = 3
        ctx.beginPath(); ctx.arc(cx, cy, 13, 0, Math.PI * 2); ctx.stroke()
        ctx.lineWidth = 1
      })
    }
    if (haveMap && picked) arrow(picked.x, picked.y, picked.yaw, picked.kind === 'pose' ? '#c792ea' : '#ffb547', 36)
    if (robot) arrow(robot.x, robot.y, robot.yaw, '#4fc3f7', 18)
  }, [status, mapImage, lowObstacles, haveMap, map, pose, pendingGoal, drawnPath, preview, view])

  const point = (event) => {
    const view = viewRef.current
    if (!view) return null
    const rect = canvasRef.current.getBoundingClientRect()
    return view.fromCanvas(event.clientX - rect.left, event.clientY - rect.top)
  }
  // Press sets the position; dragging points the arrow. A plain click keeps the
  // robot's current heading.
  const selection = (event) => {
    const start = dragRef.current
    const end = point(event)
    if (!start || !end) return null
    const dragged = Math.hypot(event.clientX - start.clientX, event.clientY - start.clientY) > DRAG_PX
    const yaw = dragged ? Math.atan2(end[1] - start.y, end[0] - start.x) : (pose?.yaw || 0)
    return { kind: tool, x: start.x, y: start.y, yaw }
  }
  // Without a tool the map is dragged; with one, the right or middle button drags
  // it. Two fingers always pinch and never pick.
  const down = (event) => {
    if (!haveMap) return
    const pointers = pointersRef.current
    const second = event.pointerType === 'touch' && (pointers.size > 0 || dragRef.current)
    const p = tool && event.button === 0 && !second ? point(event) : null
    event.currentTarget.setPointerCapture(event.pointerId)
    if (event.button === 1) event.preventDefault()
    if (p) {
      dragRef.current = { x: p[0], y: p[1], clientX: event.clientX, clientY: event.clientY, id: event.pointerId }
      if (tool !== 'path') setPreview(selection(event))
      return
    }
    if (dragRef.current) {
      pointers.set(dragRef.current.id, [dragRef.current.lastX ?? dragRef.current.clientX, dragRef.current.lastY ?? dragRef.current.clientY])
      cancel()
    }
    pointers.set(event.pointerId, [event.clientX, event.clientY])
  }
  const move = (event) => {
    const drag = dragRef.current
    if (drag?.id === event.pointerId) {
      drag.lastX = event.clientX
      drag.lastY = event.clientY
      if (tool !== 'path') setPreview(selection(event))
      return
    }
    const pointers = pointersRef.current
    const last = pointers.get(event.pointerId)
    if (!last) return
    const now = [event.clientX, event.clientY]
    const other = [...pointers].find(([id]) => id !== event.pointerId)?.[1]
    pointers.set(event.pointerId, now)
    const rect = canvasRef.current.getBoundingClientRect()
    const share = other ? 0.5 : 1          // the middle of two fingers moves half as far
    changeView((old, current, w, h) => {
      const panned = panView(old, current, w, h, (now[0] - last[0]) * share, (now[1] - last[1]) * share)
      if (!other) return panned
      const before = Math.hypot(last[0] - other[0], last[1] - other[1])
      const after = Math.hypot(now[0] - other[0], now[1] - other[1])
      return before < 1 ? panned : zoomView(panned, current, w, h, after / before, (now[0] + other[0]) / 2 - rect.left, (now[1] + other[1]) / 2 - rect.top)
    })
  }
  const cancel = () => {
    dragRef.current = null
    setPreview(null)
  }
  const release = (event) => {
    pointersRef.current.delete(event.pointerId)
    if (dragRef.current?.id === event.pointerId) cancel()
  }
  const up = (event) => {
    const start = dragRef.current
    const picked = !tool || start?.id !== event.pointerId ? null
      : tool === 'path' ? { kind: 'path', x: start.x, y: start.y } : selection(event)
    release(event)
    if (picked) onPick(picked)
  }

  const zoom = (factor) => changeView((old, current, w, h) => zoomView(old, current, w, h, factor))
  const showRobot = () => changeView((old, current, w, h) => limitView(
    { scale: Math.max(old?.scale || 0, Math.min(w, h) / ROBOT_VIEW_M), x: pose.x, y: pose.y }, current, w, h))
  return (
    <div className="lidar-canvas-frame">
      <canvas ref={canvasRef} className={`lidar-canvas ${tool ? 'picking' : view ? 'zoomed' : ''}`}
        onPointerDown={down} onPointerMove={move} onPointerUp={up} onPointerCancel={release}
        onContextMenu={(event) => { if (haveMap) event.preventDefault() }} aria-label="Lidar scan and map" />
      {haveMap && (
        <div className="lidar-zoom">
          <button type="button" aria-label="Zoom in" title="Zoom in (mouse wheel)" onClick={() => zoom(ZOOM_STEP)}>+</button>
          <button type="button" aria-label="Zoom out" title="Zoom out (mouse wheel)" disabled={!view} onClick={() => zoom(1 / ZOOM_STEP)}>−</button>
          <button type="button" title="Show the whole map" disabled={!view} onClick={() => setView(null)}>Fit</button>
          <button type="button" title="Zoom to the robot" disabled={!pose || pose.age_s >= 2} onClick={showRobot}>Robot</button>
        </div>
      )}
    </div>
  )
}
