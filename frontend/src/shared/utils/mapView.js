// Zoom and pan of the map picture. A view is null (whole map) or
// { scale, x, y }: pixels per metre and the map point at the centre of the canvas.
const MAX_SCALE = 300      // a 5 cm map cell is then 15 px wide
const clamp = (value, low, high) => Math.min(high, Math.max(low, value))

export function fitView(map, width, height) {
  const w = map.width * map.resolution
  const h = map.height * map.resolution
  return { scale: Math.min(width / w, height / h), x: map.origin_x + w / 2, y: map.origin_y + h / 2 }
}

// Never smaller than the whole map, never away from it.
export function limitView(view, map, width, height) {
  const fit = fitView(map, width, height)
  if (!view || view.scale <= fit.scale * 1.001) return null
  return {
    scale: Math.min(view.scale, Math.max(MAX_SCALE, fit.scale * 2)),
    x: clamp(view.x, map.origin_x, map.origin_x + map.width * map.resolution),
    y: clamp(view.y, map.origin_y, map.origin_y + map.height * map.resolution),
  }
}

export const toCanvasPoint = (view, width, height, [x, y]) => [width / 2 + (x - view.x) * view.scale, height / 2 - (y - view.y) * view.scale]
export const toMapPoint = (view, width, height, cx, cy) => [view.x + (cx - width / 2) / view.scale, view.y - (cy - height / 2) / view.scale]

// Zoom by a factor; the map point under (cx, cy) stays there.
export function zoomView(view, map, width, height, factor, cx = width / 2, cy = height / 2) {
  const from = view || fitView(map, width, height)
  const scale = Math.min(from.scale * factor, Math.max(MAX_SCALE, fitView(map, width, height).scale * 2))
  const [x, y] = toMapPoint(from, width, height, cx, cy)
  return limitView({ scale, x: x - (cx - width / 2) / scale, y: y + (cy - height / 2) / scale }, map, width, height)
}

export function panView(view, map, width, height, dx, dy) {
  return view && limitView({ ...view, x: view.x - dx / view.scale, y: view.y + dy / view.scale }, map, width, height)
}
