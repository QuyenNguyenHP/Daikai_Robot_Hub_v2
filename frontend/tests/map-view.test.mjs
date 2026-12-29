import { test } from 'node:test'
import assert from 'node:assert/strict'
import { fitView, limitView, panView, toCanvasPoint, toMapPoint, zoomView } from '../src/shared/utils/mapView.js'

const map = { width: 400, height: 200, resolution: 0.05, origin_x: -3, origin_y: -4 }
const W = 800
const H = 500
const near = (a, b) => a.forEach((value, i) => assert.ok(Math.abs(value - b[i]) < 1e-9, `${a} != ${b}`))

test('the whole map is shown first and points convert both ways', () => {
  const fit = fitView(map, W, H)
  near(toCanvasPoint(fit, W, H, [-3, 6]), [0, 50])
  near(toMapPoint(fit, W, H, ...toCanvasPoint(fit, W, H, [1.23, -0.5])), [1.23, -0.5])
})

test('zooming keeps the map point under the cursor', () => {
  let view = null
  const before = toMapPoint(fitView(map, W, H), W, H, 500, 200)
  for (let i = 0; i < 3; i += 1) view = zoomView(view, map, W, H, 1.5, 500, 200)
  near(toMapPoint(view, W, H, 500, 200), before)
})

test('zoom is limited and zooming out ends at the whole map', () => {
  const close = zoomView(null, map, W, H, 1000)
  assert.equal(close.scale, 300)
  assert.equal(zoomView(close, map, W, H, 0.0001), null)
})

test('panning follows the pointer and stays on the map', () => {
  const view = zoomView(null, map, W, H, 4)
  const moved = panView(view, map, W, H, 30, -20)
  near(toCanvasPoint(moved, W, H, [view.x, view.y]), [W / 2 + 30, H / 2 - 20])
  assert.equal(panView(view, map, W, H, 1e6, 0).x, -3)
  assert.equal(panView(null, map, W, H, 30, 30), null)
  assert.equal(limitView(null, map, W, H), null)
})
