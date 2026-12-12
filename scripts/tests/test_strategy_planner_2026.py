import importlib.util
import json
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import unittest
from html.parser import HTMLParser

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('strategy_builder', ROOT / 'scripts/build_strategy_planner_2026.py')
builder = importlib.util.module_from_spec(spec)
spec.loader.exec_module(builder)


class Structure(HTMLParser):
    def __init__(self):
        super().__init__()
        self.ids, self.resources = [], []

    def handle_starttag(self, tag, attrs):
        attrs = dict(attrs)
        if 'id' in attrs:
            self.ids.append(attrs['id'])
        if tag in ('script', 'img', 'iframe', 'link') and ('src' in attrs or 'href' in attrs):
            self.resources.append(attrs.get('src', attrs.get('href')))


class StrategyPlannerTests(unittest.TestCase):
    def test_self_contained_current_build(self):
        html = builder.build()
        self.assertEqual(builder.OUTPUT.read_text(), html)
        self.assertNotIn('/*__STRATEGY_', html)
        parsed = Structure()
        parsed.feed(html)
        self.assertEqual(len(parsed.ids), len(set(parsed.ids)))
        self.assertEqual(parsed.resources, [])
        self.assertLess(len(html.encode()), 500_000)
        self.assertIn('data:image/webp;base64,', html)
        self.assertNotRegex(html, r'\bfetch\s*\(|new\s+XMLHttpRequest|serviceWorker')

    def test_asset_and_actual_opmode_names(self):
        data = builder.load_data()
        self.assertEqual(data['builtDate'], '2026-12-12')
        self.assertEqual(data['manualVersion'], 'TU13')
        self.assertEqual(data['field']['imageTileSpanInches'], 144)
        self.assertIn('Apache License', data['field']['licenseText'])
        for key in ('solo', 'eight', 'preloads'):
            source = (ROOT / data['auton'][key]['source']).read_text()
            self.assertIn('name = "' + data['auton'][key]['label'] + '"', source)

    def test_interactions_models_and_routes(self):
        if not shutil.which('node'):
            self.skipTest('Node required for offline interaction checks')
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'data.json'
            path.write_text(json.dumps(builder.load_data()))
            result = subprocess.run(['node', str(ROOT / 'scripts/tests/check_strategy_planner_2026.js'),
                                     str(path), str(builder.OUTPUT)], text=True, capture_output=True)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            summary = json.loads(result.stdout)
            self.assertGreater(summary['checks'], 3000)
            self.assertTrue(summary['offlineMount'])


if __name__ == '__main__':
    unittest.main()
