"""Run report: assembly, rounding, schema validation and file output."""

import json
import math
import os
from pathlib import Path

SCHEMA_VERSION = 2  # 2: metrics.zones and params.zones_allowed (delivery_bot_core#78)
SCHEMA_FILE = 'run_metrics.schema.json'
DIGITS = 6  # floats are rounded, so equal inputs give byte-identical files


def build(run, metrics: dict, notes: list[str], params: dict, inputs: dict[str, int], source: str) -> dict:
    return _round({
        'schema_version': SCHEMA_VERSION,
        'run_id': run.run_id,
        'run_index': run.index,
        'source': source,
        'start_stamp_ns': run.start,
        'end_stamp_ns': run.end,
        'outcome': run.outcome,
        'goal': None if run.goal is None else {'x': run.goal[0], 'y': run.goal[1]},
        'params': params,
        'inputs': dict(sorted(inputs.items())),
        'metrics': metrics,
        'notes': run.notes + notes,
    })


def _round(value):
    if isinstance(value, float):
        if not math.isfinite(value):
            return None
        return round(value, DIGITS)
    if isinstance(value, dict):
        return {k: _round(v) for k, v in value.items()}
    if isinstance(value, list | tuple):
        return [_round(v) for v in value]
    return value


def dumps(report: dict) -> str:
    return json.dumps(report, indent=2, sort_keys=True) + '\n'


def schema_path() -> Path:
    """The schema next to the package source, else in the installed share directory."""
    local = Path(__file__).resolve().parent.parent / 'schema' / SCHEMA_FILE
    if local.is_file():
        return local
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('delivery_bot_evaluation')) / 'schema' / SCHEMA_FILE


def load_schema() -> dict:
    return json.loads(schema_path().read_text())


def validate(report: dict, schema: dict | None = None):
    """Raises jsonschema.ValidationError if the report doesn't match the schema."""
    import jsonschema
    jsonschema.validate(report, schema or load_schema())


def write(report: dict, output_dir: str) -> str:
    os.makedirs(output_dir, exist_ok=True)
    path = os.path.join(output_dir, f'{report["run_id"]}.json')
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        f.write(dumps(report))
    os.replace(tmp, path)
    return path
