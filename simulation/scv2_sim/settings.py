"""Shared settings and provenance; the dashboard owns no simulator defaults."""
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
from . import __version__


def default_settings():
    from .model import Config
    return asdict(Config())


def load_case_catalog():
    return json.loads(Path(__file__).with_name('load_cases.json').read_text(encoding='utf-8'))


def noisy_linear_settings():
    return {**default_settings(), **json.loads(Path(__file__).with_name('noisy_linear.json').read_text())}


def load_case_settings(case_id):
    data=load_case_catalog()
    case=next(c for c in data['cases'] if c['id']==case_id)
    return {**default_settings(), **data['base'], **case['overrides']}


def provenance():
    from .model import source_manifest
    folder=Path(__file__).parent
    hashes={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in folder.glob('*.py')}
    if not hashes:
        return json.loads((folder/'build_manifest.json').read_text(encoding='utf-8'))
    return {'package':'scv2-simulator','version':__version__,
            'source':'scv2/simulation/scv2_sim','sha256':hashes,'firmware':source_manifest()}


def telemetry_extension_fields():
    return json.loads(Path(__file__).with_name('t2_fields.json').read_text())
