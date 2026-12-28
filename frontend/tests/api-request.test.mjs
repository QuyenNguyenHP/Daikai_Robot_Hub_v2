import { test } from 'node:test'
import assert from 'node:assert/strict'

// Load the API module with the same origin/env globals supplied by Vite.
globalThis.window = { location: { origin: 'http://localhost', hostname: 'localhost', protocol: 'http:' } }
const api = {
  ...await import('../src/shared/api/vision.js'),
  ...await import('../src/features/robot-navigation/api.js'),
}

test('stop returns the backend status', async (t) => {
  t.mock.method(globalThis, 'fetch', async () => ({
    ok: true, json: async () => ({ views: { depth: false } }),
  }))
  assert.deepEqual(await api.stopRobotStereoView('depth'), { views: { depth: false } })
})

test('unresponsive stop expires after eight seconds with an actionable error', async (t) => {
  let requestedTimeout
  t.mock.method(globalThis, 'setTimeout', (callback, delay) => {
    requestedTimeout = delay
    queueMicrotask(callback)
    return 1
  })
  t.mock.method(globalThis, 'clearTimeout', () => {})
  t.mock.method(globalThis, 'fetch', (_url, options) => new Promise((_resolve, reject) => {
    options.signal.addEventListener('abort', () => reject(new DOMException('Aborted', 'AbortError')))
  }))
  await assert.rejects(api.stopRobotStereoView('depth'), /No response from backend.*may still be pending/)
  assert.equal(requestedTimeout, 8000)
})

test('robot rejection remains visible', async (t) => {
  t.mock.method(globalThis, 'fetch', async () => ({
    ok: false, status: 409, json: async () => ({ detail: 'Robot control is busy.' }),
  }))
  await assert.rejects(api.stopNavigation(), /Robot control is busy/)
})

test('goal validation identifies the rejected field and constraint', async (t) => {
  t.mock.method(globalThis, 'fetch', async () => ({
    ok: false, status: 422, json: async () => ({ detail: [
      { loc: ['body', 'max_linear'], msg: 'Input should be less than or equal to 0.5' },
    ] }),
  }))
  await assert.rejects(api.startNavigation({ max_linear: 1 }),
    /max_linear: Input should be less than or equal to 0.5/)
})
