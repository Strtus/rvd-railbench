"""Read a controller or parameter artifact without recording its path or contents."""

import hashlib
import os
from pathlib import Path


def fingerprint_file(path: Path) -> tuple[str, int]:
    path = path.expanduser()
    if not path.is_file():
        raise ValueError("expected a readable regular file")
    digest = hashlib.sha256()
    size = 0
    with path.open("rb") as stream:
        before = os.fstat(stream.fileno())
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
            size += len(chunk)
        after = os.fstat(stream.fileno())
    if size != before.st_size or size != after.st_size or before.st_mtime_ns != after.st_mtime_ns:
        raise ValueError("artifact changed while computing SHA-256")
    return digest.hexdigest(), size
