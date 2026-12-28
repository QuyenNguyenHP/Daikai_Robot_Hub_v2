import { useCallback, useEffect, useRef, useState } from 'react'
import { getLidarMapDetail, saveLidarMapAs, setLidarMapZones, setLidarMapLowObstacles, deleteLidarMap } from '../../../shared/api/lidar.js'

// Saved-map values (nav2_map_server trinary): wall, unknown, free.
const VALUES = { wall: 0, unknown: 205, free: 254 }
const COLORS = { 0: [17, 24, 39], 205: [205, 205, 205], 254: [255, 255, 255] }
const TOOLS = [
  ['free', 'Erase (free)'],
  ['wall', 'Wall'],
  ['unknown', 'Unknown'],
  ['low', 'Erase low obstacle'],
  ['zone', 'Keep-out zone'],
  ['remove-zone', 'Remove zone'],
]
const LOW = [142, 92, 240]           // low obstacles recorded by the D415; 0 in their own layer
const HISTORY = 20

function decode(base64) {
  const text = atob(base64)
  const bytes = new Uint8Array(text.length)
  for (let i = 0; i < text.length; i += 1) bytes[i] = text.charCodeAt(i)
  return bytes
}

function encode(bytes) {
  let text = ''
  for (let i = 0; i < bytes.length; i += 0x8000) text += String.fromCharCode.apply(null, bytes.subarray(i, i + 0x8000))
  return btoa(text)
}

const countLow = (layer) => layer.reduce((sum, value) => sum + (value === 0 ? 1 : 0), 0)

export function MapEditor({ maps, activeMap, initialMap, disabled }) {
  const [name, setName] = useState('')
  const [detail, setDetail] = useState(null)
  const [zones, setZones] = useState([])
  const [tool, setTool] = useState('free')
  const [brush, setBrush] = useState(3)
  const [zoom, setZoom] = useState(2)
  const [pixelsDirty, setPixelsDirty] = useState(false)
  const [lowDirty, setLowDirty] = useState(false)
  const [lowCount, setLowCount] = useState(0)
  const [zonesDirty, setZonesDirty] = useState(false)
  const [newName, setNewName] = useState('')
  const [busy, setBusy] = useState('')
  const [message, setMessage] = useState('')
  const [error, setError] = useState('')
  const [draft, setDraft] = useState(null)
  const [historySize, setHistorySize] = useState(0)
  const canvasRef = useRef(null)
  const wrapRef = useRef(null)
  const pixels = useRef(null)
  const low = useRef(null)
  const image = useRef(null)          // offscreen canvas, one pixel per map cell
  const imageData = useRef(null)
  const history = useRef([])
  const stroke = useRef(null)
  const pixelEdits = useRef(0)        // brush strokes since the map was opened, minus undone ones

  useEffect(() => {
    if (!name && maps?.length) setName(initialMap && maps.includes(initialMap) ? initialMap : maps[maps.length - 1])
  }, [maps, initialMap, name])

  const paintCells = useCallback((x0, y0, x1, y1) => {
    const { width } = detail
    const data = imageData.current.data
    for (let row = y0; row <= y1; row += 1) {
      for (let col = x0; col <= x1; col += 1) {
        const value = pixels.current[row * width + col]
        const [r, g, b] = low.current[row * width + col] === 0 ? LOW : COLORS[value] || COLORS[205]
        const i = (row * width + col) * 4
        data[i] = r; data[i + 1] = g; data[i + 2] = b; data[i + 3] = 255
      }
    }
    image.current.getContext('2d').putImageData(imageData.current, 0, 0, x0, y0, x1 - x0 + 1, y1 - y0 + 1)
  }, [detail])

  const load = useCallback(async (mapName) => {
    if (!mapName) return
    setBusy('load'); setError(''); setMessage('')
    try {
      const next = await getLidarMapDetail(mapName)
      pixels.current = decode(next.pixels)
      low.current = decode(next.low_obstacles)
      setLowCount(countLow(low.current))
      setLowDirty(false)
      const offscreen = document.createElement('canvas')
      offscreen.width = next.width
      offscreen.height = next.height
      image.current = offscreen
      imageData.current = offscreen.getContext('2d').createImageData(next.width, next.height)
      history.current = []
      pixelEdits.current = 0
      setHistorySize(0)
      setPixelsDirty(false)
      setZonesDirty(false)
      setZones(next.zones || [])
      setNewName(`${mapName}_clean`.slice(0, 40))
      const room = (wrapRef.current?.clientWidth || 800) - 4
      setZoom(Math.max(0.25, Math.min(8, Math.floor((room / next.width) * 4) / 4)))
      setDetail({ ...next, pixels: undefined, low_obstacles: undefined })
    } catch (failure) { setError(failure.message); setDetail(null) } finally { setBusy('') }
  }, [])

  // Fill the offscreen image once a map is loaded.
  useEffect(() => {
    if (detail && pixels.current) paintCells(0, 0, detail.width - 1, detail.height - 1)
  }, [detail, paintCells])

  const draw = useCallback(() => {
    const canvas = canvasRef.current
    if (!canvas || !detail || !image.current) return
    const width = Math.round(detail.width * zoom)
    const height = Math.round(detail.height * zoom)
    if (canvas.width !== width || canvas.height !== height) { canvas.width = width; canvas.height = height }
    const ctx = canvas.getContext('2d')
    ctx.imageSmoothingEnabled = false
    ctx.drawImage(image.current, 0, 0, width, height)
    const toCanvas = (x, y) => [((x - detail.origin_x) / detail.resolution) * zoom,
      (detail.height - (y - detail.origin_y) / detail.resolution) * zoom]
    const rect = (zone, fill, line) => {
      const [ax, ay] = toCanvas(zone.x0, zone.y1)
      const [bx, by] = toCanvas(zone.x1, zone.y0)
      ctx.fillStyle = fill
      ctx.strokeStyle = line
      ctx.lineWidth = 2
      ctx.fillRect(ax, ay, bx - ax, by - ay)
      ctx.strokeRect(ax, ay, bx - ax, by - ay)
    }
    zones.forEach((zone) => rect(zone, 'rgba(255,152,0,.30)', '#ff9800'))
    if (draft) rect(draft, 'rgba(255,152,0,.18)', '#ffc107')
  }, [detail, zoom, zones, draft])

  useEffect(() => { draw() }, [draw])

  const cell = (event) => {
    const box = canvasRef.current.getBoundingClientRect()
    const x = (event.clientX - box.left) / zoom
    const y = (event.clientY - box.top) / zoom
    return { col: Math.floor(x), row: Math.floor(y),
      wx: detail.origin_x + x * detail.resolution, wy: detail.origin_y + (detail.height - y) * detail.resolution }
  }

  const remember = (layer) => {
    history.current.push({ pixels: layer === 'pixels' ? pixels.current.slice() : null,
      low: layer === 'low' ? low.current.slice() : null, zones })
    if (history.current.length > HISTORY) history.current.shift()
    setHistorySize(history.current.length)
  }

  const brushAt = (col, row) => {
    const { width, height } = detail
    const [target, value] = tool === 'low' ? [low.current, 254] : [pixels.current, VALUES[tool]]
    const r = brush - 1
    const x0 = Math.max(0, col - r); const x1 = Math.min(width - 1, col + r)
    const y0 = Math.max(0, row - r); const y1 = Math.min(height - 1, row + r)
    if (x0 > x1 || y0 > y1) return
    for (let y = y0; y <= y1; y += 1) {
      for (let x = x0; x <= x1; x += 1) {
        if ((x - col) ** 2 + (y - row) ** 2 <= r * r + r) target[y * width + x] = value
      }
    }
    paintCells(x0, y0, x1, y1)
  }

  const brushLine = (from, to) => {
    const steps = Math.max(1, Math.ceil(Math.hypot(to.col - from.col, to.row - from.row)))
    for (let i = 1; i <= steps; i += 1) {
      brushAt(Math.round(from.col + ((to.col - from.col) * i) / steps), Math.round(from.row + ((to.row - from.row) * i) / steps))
    }
  }

  const down = (event) => {
    if (!detail || disabled || busy) return
    const at = cell(event)
    canvasRef.current.setPointerCapture(event.pointerId)
    if (tool === 'remove-zone') {
      const index = zones.findIndex((z) => at.wx >= z.x0 && at.wx <= z.x1 && at.wy >= z.y0 && at.wy <= z.y1)
      if (index >= 0) {
        remember('zones')
        setZones(zones.filter((_, i) => i !== index))
        setZonesDirty(true)
      }
      return
    }
    if (tool === 'zone') {
      stroke.current = { start: at }
      setDraft({ x0: at.wx, y0: at.wy, x1: at.wx, y1: at.wy })
      return
    }
    remember(tool === 'low' ? 'low' : 'pixels')
    stroke.current = { last: at }
    brushAt(at.col, at.row)
    if (tool === 'low') setLowDirty(true)
    else {
      pixelEdits.current += 1
      setPixelsDirty(true)
    }
    draw()
  }

  const move = (event) => {
    const current = stroke.current
    if (!current) return
    const at = cell(event)
    if (tool === 'zone') {
      setDraft({ x0: Math.min(current.start.wx, at.wx), y0: Math.min(current.start.wy, at.wy),
        x1: Math.max(current.start.wx, at.wx), y1: Math.max(current.start.wy, at.wy) })
      return
    }
    brushLine(current.last, at)
    current.last = at
    draw()
  }

  const up = () => {
    const current = stroke.current
    stroke.current = null
    if (tool === 'zone' && current && draft) {
      setDraft(null)
      if (draft.x1 - draft.x0 >= 0.1 && draft.y1 - draft.y0 >= 0.1) {
        remember('zones')
        const round = (v) => Math.round(v * 1000) / 1000
        setZones([...zones, { x0: round(draft.x0), y0: round(draft.y0), x1: round(draft.x1), y1: round(draft.y1) }])
        setZonesDirty(true)
      }
    }
  }

  const undo = () => {
    const last = history.current.pop()
    setHistorySize(history.current.length)
    if (!last) return
    if (last.pixels) {
      pixels.current = last.pixels
      paintCells(0, 0, detail.width - 1, detail.height - 1)
      pixelEdits.current -= 1
      setPixelsDirty(pixelEdits.current > 0)
    }
    if (last.low) {
      low.current = last.low
      paintCells(0, 0, detail.width - 1, detail.height - 1)
      setLowDirty(true)
    }
    if (last.zones !== zones) {
      setZones(last.zones)
      setZonesDirty(true)
    }
    draw()
  }

  const act = async (label, action) => {
    setBusy(label); setError(''); setMessage('')
    try { return await action() } catch (failure) { setError(failure.message) } finally { setBusy('') }
    return null
  }

  const saveZones = () => act('zones', async () => {
    const result = await setLidarMapZones(name, zones)
    setZonesDirty(false)
    setMessage(result.warning || (result.active
      ? `Saved ${zones.length} keep-out zone(s); they apply now on ${name}.`
      : `Saved ${zones.length} keep-out zone(s) for ${name}. They apply when you navigate on this map.`))
  })

  const saveLow = () => act('low', async () => {
    const result = await setLidarMapLowObstacles(name, encode(low.current))
    setLowDirty(false)
    setLowCount(result.low_obstacle_cells)
    setMessage(result.warning || `Saved the low obstacles of ${name} (${result.low_obstacle_cells} cells)${result.active ? '; Nav2 plans with them now' : ''}.`)
  })

  const saveAs = () => act('save-as', async () => {
    await saveLidarMapAs(name, newName, encode(pixels.current), zones, encode(low.current))
    setMessage(`Saved the cleaned map as ${newName} (with its low obstacles and ${zones.length} zone(s)). Load it on the Robot Navigation page to use it.`)
    setPixelsDirty(false)
    setZonesDirty(false)
    setName(newName)
    await load(newName)
  })

  const remove = () => {
    if (!window.confirm(`Delete map ${name} with its low obstacles and keep-out zones? This cannot be undone.`)) return
    void act('delete', async () => {
      await deleteLidarMap(name)
      setDetail(null)
      setName('')
      setMessage(`Deleted ${name}.`)
    })
  }

  const locked = Boolean(busy) || disabled
  const nameValid = /^[A-Za-z0-9_-]{1,40}$/.test(newName) && !(maps || []).includes(newName)

  return (
    <section className="panel lidar-panel lidar-editor">
      <div className="panel-heading">
        <div><p className="eyebrow">SAVED MAPS</p><h2>Map editor &amp; keep-out zones</h2></div>
        {detail && <span className="status-pill">{detail.width}×{detail.height} · {detail.resolution} m{lowCount ? ` · ${lowCount} low obstacle cells` : ''}</span>}
      </div>
      <div className="lidar-row">
        <select className="lidar-input" value={name} onChange={(e) => setName(e.target.value)} disabled={locked || !maps?.length}>
          {!maps?.length && <option value="">No saved maps</option>}
          {(maps || []).map((m) => <option key={m} value={m}>{m}{m === activeMap ? ' (navigating)' : ''}</option>)}
        </select>
        <button className="button secondary" disabled={locked || !name} onClick={() => {
          if ((pixelsDirty || zonesDirty || lowDirty) && !window.confirm('Discard unsaved changes?')) return
          void load(name)
        }}>{detail && detail.name === name ? 'Reload' : 'Open'}</button>
        <button className="button danger" disabled={locked || !name || name === activeMap} onClick={remove}>Delete</button>
      </div>
      {detail && (
        <>
          <div className="lidar-editor-tools">
            {TOOLS.map(([key, label]) => (
              <button key={key} className={`button secondary ${tool === key ? 'active' : ''}`} disabled={locked} onClick={() => setTool(key)}>{label}</button>
            ))}
            <button className="button secondary" disabled={locked || !historySize} onClick={undo}>Undo</button>
          </div>
          <div className="ros2-settings">
            <label>Brush (cells)<input type="number" min="1" max="20" value={brush} onChange={(e) => setBrush(Math.max(1, Math.min(20, Number(e.target.value) || 1)))} /></label>
            <label>Zoom (px per cell)<input type="number" min="0.25" max="8" step="0.25" value={zoom} onChange={(e) => setZoom(Math.max(0.25, Math.min(8, Number(e.target.value) || 1)))} /></label>
          </div>
          <div className="lidar-editor-canvas" ref={wrapRef}>
            <canvas ref={canvasRef} onPointerDown={down} onPointerMove={move} onPointerUp={up} onPointerCancel={up}
              style={{ cursor: tool === 'zone' || tool === 'remove-zone' ? 'crosshair' : 'cell' }} aria-label="Map editor" />
          </div>
          <p className="mode-detail">
            White: free · grey: unknown · black: wall · purple: low obstacle recorded by the D415 · orange: keep-out zone. Erase (free) removes ghost rays and people; Wall closes gaps and doorways.
            Drag a rectangle for a keep-out zone. While you navigate on this map, Nav2 plans around the zones and the Hub stops Navigation
            from moving into them (turning and leaving stay allowed). Zones need a correct pose: localize first.
            Low obstacles are used for planning only, never to find the robot position. Use Erase low obstacle when a chair or box has moved away.
          </p>
          <div className="lidar-row">
            <button className="button primary" disabled={locked || !zonesDirty} onClick={saveZones}>Save zones on {name}</button>
            <button className="button primary" disabled={locked || !lowDirty} onClick={saveLow}>Save low obstacles on {name}</button>
          </div>
          <div className="lidar-row">
            <input className="lidar-input" placeholder="new map name" value={newName} maxLength={40}
              onChange={(e) => setNewName(e.target.value.replace(/[^A-Za-z0-9_-]/g, ''))} />
            <button className="button primary" disabled={locked || !nameValid || (!pixelsDirty && !zonesDirty && !lowDirty)} onClick={saveAs}>Save as new map</button>
          </div>
          {newName && !nameValid && <p className="mode-detail">Choose a new name: {newName} already exists or is invalid.</p>}
          {(pixelsDirty || zonesDirty || lowDirty) && <p className="mode-detail">Unsaved: {[pixelsDirty && 'map cleanup', zonesDirty && 'zones', lowDirty && 'low obstacles'].filter(Boolean).join(' and ')}. Cleaned walls are saved only as a new map; the walls of {name} are never changed.</p>}
        </>
      )}
      {message && <p className="mode-detail">{message}</p>}
      {error && <p className="error-message">{error}</p>}
    </section>
  )
}

export default MapEditor
