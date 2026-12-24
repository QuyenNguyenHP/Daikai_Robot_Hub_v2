"""Route names, paths and verbs used by the UI and existing clients."""
import os
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from fastapi.testclient import TestClient

from backend.main import create_app


class ApiContractTests(unittest.TestCase):
    def test_registered_routes(self):
        application = create_app()
        operations = application.openapi()['paths']
        for line in Path(__file__).with_name('routes.txt').read_text().splitlines():
            method, path, name = line.split()
            with self.subTest(path=path, method=method):
                params = {p[1:-1]: 'sample' for p in path.split('/') if p.startswith('{')}
                url = application.url_path_for(name, **params)
                self.assertEqual(str(url), path.format(**params))
                if method == 'WS':
                    self.assertEqual(url.protocol, 'websocket')
                else:
                    self.assertIn(method.lower(), operations[path])

    def test_static_mount_does_not_shadow_api(self):
        with patch.dict(os.environ, {'R1_SERVE_FRONTEND': '1'}):
            application = create_app()
        battery = application.state.robot_battery = Mock()
        battery.status.return_value = {'configured': False}
        # Avoid running the hardware lifespan.
        client = TestClient(application)
        self.addCleanup(client.close)
        self.assertEqual(client.get('/api/robot/battery').json(), {'configured': False})
        battery.status.assert_called_once()
