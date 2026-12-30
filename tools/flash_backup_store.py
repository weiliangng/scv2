"""Content-addressed flash backups; SQLite indexes runs, SHA-256 identifies bytes."""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import sqlite3
import uuid


def digest(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def atomic_json(path: Path, value: dict) -> None:
    temporary = path.with_name(path.name + '.' + uuid.uuid4().hex + '.tmp')
    temporary.write_text(json.dumps(value, indent=2) + '\n', encoding='utf-8')
    os.replace(temporary, path)


def register(root: Path, run: Path, backup: Path, image: Path, *, consume=False) -> dict:
    root, run, backup, image = [p.resolve() for p in (root, run, backup, image)]
    run_id = run.relative_to(root).as_posix()
    root.mkdir(parents=True, exist_ok=True)
    run.mkdir(parents=True, exist_ok=True)
    inputs = [backup.read_bytes(), image.read_bytes()]
    if len(inputs[0]) != 131072 or not 0 < len(inputs[1]) <= 118784:
        raise ValueError('Expected a complete 128 KiB backup and a 1..116 KiB application')
    metadata_file = run / 'programming.json'
    metadata = json.loads(metadata_file.read_text(encoding='utf-8-sig')) if metadata_file.exists() else {}
    now = datetime.now(timezone.utc).isoformat()
    database = sqlite3.connect(root / 'index.sqlite3', timeout=30)
    try:
        database.execute('PRAGMA synchronous=FULL')
        database.execute('CREATE TABLE IF NOT EXISTS objects (sha256 TEXT PRIMARY KEY, bytes INTEGER NOT NULL, path TEXT NOT NULL UNIQUE)')
        database.execute('CREATE TABLE IF NOT EXISTS runs (run_id TEXT PRIMARY KEY, metadata_json TEXT NOT NULL)')
        database.execute('BEGIN IMMEDIATE')
        references = []
        for data in inputs:
            sha = digest(data)
            row = database.execute('SELECT bytes,path FROM objects WHERE sha256=?', (sha,)).fetchone()
            relative = f'objects/{sha}.bin'
            path = root / relative
            if row:
                if row != (len(data), relative):
                    raise ValueError(f'Invalid backup index entry: {sha}')
                if not path.is_file() or digest(path.read_bytes()) != sha:
                    raise ValueError(f'Missing or corrupt backup object: {sha}')
            else:
                path.parent.mkdir(exist_ok=True)
                if path.exists():
                    if path.read_bytes() != data:
                        raise ValueError(f'Corrupt unindexed object: {sha}')
                else:
                    temporary = path.with_suffix('.' + uuid.uuid4().hex + '.tmp')
                    with temporary.open('xb') as output:
                        output.write(data)
                        output.flush()
                        os.fsync(output.fileno())
                    os.replace(temporary, path)
                database.execute('INSERT INTO objects VALUES (?,?,?)', (sha, len(data), relative))
            references.append({'sha256': sha, 'bytes': len(data), 'path': relative})
        metadata.update({'backup_format': 2, 'indexed_at': now, 'run_id': run_id,
                         'full_flash': references[0], 'candidate': references[1]})
        database.execute('INSERT OR REPLACE INTO runs VALUES (?,?)', (run_id, json.dumps(metadata)))
        database.commit()
        atomic_json(metadata_file, metadata)
        # Only remove verified inputs inside this backup root, after both the
        # database and human-readable manifest are durable. Never remove a build output.
        if consume:
            for source, data in zip((backup, image), inputs):
                if source.is_relative_to(root) and source.parent != root / 'objects':
                    if source.read_bytes() != data:
                        raise ValueError('Input changed during backup registration')
                    stored = root / f'objects/{digest(data)}.bin'
                    if stored.read_bytes() != data:
                        raise ValueError('Backup changed before duplicate removal')
                    source.unlink()
        return metadata
    finally:
        database.close()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, required=True)
    parser.add_argument('--run-dir', type=Path)
    parser.add_argument('--backup', type=Path)
    parser.add_argument('--image', type=Path)
    parser.add_argument('--import-existing', action='store_true')
    parser.add_argument('--consume-sources', action='store_true')
    args = parser.parse_args()
    if args.import_existing:
        count = 0
        for run in sorted(args.root.iterdir()):
            backup, image = run / 'before-full-flash.bin', run / 'programmed.bin'
            if run.is_dir() and backup.is_file() and image.is_file():
                register(args.root, run, backup, image, consume=args.consume_sources)
                count += 1
        print(json.dumps({'imported_runs': count}))
    else:
        if not all((args.run_dir, args.backup, args.image)):
            parser.error('--run-dir, --backup and --image are required')
        print(json.dumps(register(args.root, args.run_dir, args.backup, args.image,
                                  consume=args.consume_sources)))


if __name__ == '__main__':
    main()
