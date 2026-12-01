"""Verify the runtime's original checksums and the additional records in a sealed run."""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import sys
import tempfile
from dataclasses import dataclass
from pathlib import Path

from .external_identity import fingerprint_file

MANIFEST = "run_manifest.json"
CHECKSUMS = "checksums.sha256"
CORE = {"configuration.ini", "metadata.json", "controller.csv", "events.jsonl", "summary.json"}
OPTIONAL_CORE = {"initial_state.csv", "trajectory.csv"}
SUPPLEMENTS = {"rail_node.json", "sensors.csv", "bridge_commands.csv"}
SOURCES = {"simulator": "local-simulator", "bridge": "node-bridge"}
DIGEST = re.compile("[0-9a-f]{64}")


@dataclass(frozen=True)
class Verification:
    coverage: str
    source: str
    file_count: int


def _file(directory: Path, name: str) -> Path:
    path = directory / name
    if path.is_symlink() or not path.is_file():
        raise ValueError(f"missing or invalid file: {name}")
    return path


def _hash(directory: Path, name: str) -> str:
    digest = hashlib.sha256()
    with _file(directory, name).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def _object(pairs: list[tuple]) -> dict:
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"duplicate JSON key: {key}")
        result[key] = value
    return result


def _json(directory: Path, name: str) -> dict:
    data = json.loads(_file(directory, name).read_text(encoding="utf-8"), object_pairs_hook=_object)
    if not isinstance(data, dict):
        raise ValueError(f"expected a JSON object: {name}")
    return data


def _runtime_files(directory: Path) -> set[str]:
    entries: set[str] = set()
    for line in _file(directory, CHECKSUMS).read_text(encoding="ascii").splitlines():
        digest, separator, name = line.partition("  ")
        if not separator or not DIGEST.fullmatch(digest) or name not in CORE | OPTIONAL_CORE or name in entries:
            raise ValueError(f"invalid entry in {CHECKSUMS}: {line!r}")
        if _hash(directory, name) != digest:
            raise ValueError(f"SHA-256 mismatch: {name}")
        entries.add(name)

    required = CORE | {name for name in OPTIONAL_CORE if os.path.lexists(directory / name)}
    if required - entries:
        raise ValueError(f"incomplete {CHECKSUMS}: missing {', '.join(sorted(required - entries))}")
    return entries


def _source(metadata: dict) -> str:
    rail = metadata.get("rail")
    if rail not in ("simulator", "bridge") or metadata.get("run_manifest_writer") not in ("runtime", "launcher"):
        raise ValueError("invalid source or writer in metadata.json")
    if metadata.get("run_manifest_required") is not True:
        raise ValueError("missing run_manifest_required declaration")
    return SOURCES[rail]


def _manifest_files(directory: Path, metadata: dict) -> set[str]:
    files = {CHECKSUMS, "commands.jsonl"}
    files.update(name for name in SUPPLEMENTS if os.path.lexists(directory / name))
    if metadata["run_manifest_writer"] == "launcher" and metadata["rail"] == "bridge":
        files.add("rail_node.json")
    return files


def _verify_controller_identity(metadata: dict, controller_file: Path | None = None,
                                parameters_file: Path | None = None) -> None:
    identity = metadata.get("external_controller", {})
    if "external_controller" in metadata:
        if (metadata.get("controller") != "external-reference" or not isinstance(identity, dict)
                or not identity or set(identity) - {"version", "artifact", "parameters"}):
            raise ValueError("invalid external_controller in metadata.json")
        if "version" in identity:
            version = identity["version"]
            if (not isinstance(version, str) or not 1 <= len(version.encode("utf-8")) <= 80
                    or any(ord(c) < 32 or 127 <= ord(c) <= 159 for c in version)):
                raise ValueError("invalid external controller version in metadata.json")
    for role, candidate in (("artifact", controller_file), ("parameters", parameters_file)):
        if role not in identity:
            if candidate is not None:
                raise ValueError(f"no recorded external controller {role} fingerprint")
            continue
        item = identity[role]
        if (not isinstance(item, dict) or set(item) != {"sha256", "bytes"}
                or not isinstance(item["sha256"], str) or not DIGEST.fullmatch(item["sha256"])
                or type(item["bytes"]) is not int or not 0 <= item["bytes"] < 2**64):
            raise ValueError(f"invalid external controller {role} fingerprint in metadata.json")
        if candidate is not None and fingerprint_file(candidate) != (item["sha256"], item["bytes"]):
            raise ValueError(f"external controller {role} fingerprint mismatch")


def verify_run(directory: Path, *, controller_file: Path | None = None,
               parameters_file: Path | None = None) -> Verification:
    """Check file integrity without starting the runtime, replaying a controller, or contacting a node."""
    core = _runtime_files(directory)
    metadata = _json(directory, "metadata.json")
    _verify_controller_identity(metadata, controller_file, parameters_file)
    if not os.path.lexists(directory / MANIFEST):
        if "run_manifest_required" in metadata or "run_manifest_writer" in metadata:
            raise ValueError(f"run is unsealed: missing {MANIFEST}")
        return Verification("legacy-limited", "unknown", len(core))

    source = _source(metadata)
    manifest = _json(directory, MANIFEST)
    if type(manifest.get("schema_version")) is not int or manifest["schema_version"] != 1:
        raise ValueError("unsupported run manifest version")
    if manifest.get("source") != source:
        raise ValueError("manifest source differs from metadata.json")
    files = manifest.get("files")
    if not isinstance(files, dict):
        raise ValueError("missing manifest file list")
    expected = _manifest_files(directory, metadata)
    if set(files) != expected:
        differences = sorted(set(files) ^ expected)
        raise ValueError(f"manifest file list differs from run files: {', '.join(differences)}")
    for name, digest in files.items():
        if not isinstance(digest, str) or not DIGEST.fullmatch(digest) or _hash(directory, name) != digest:
            raise ValueError(f"SHA-256 mismatch: {name}")
    return Verification("sealed", source, len(core) + len(files))


def _write_json(path: Path, data: dict) -> None:
    descriptor, name = tempfile.mkstemp(dir=path.parent, prefix=path.name + ".", suffix=".tmp")
    temporary = Path(name)
    try:
        with os.fdopen(descriptor, "w", encoding="utf-8") as stream:
            json.dump(data, stream, indent=2, allow_nan=False)
            stream.write("\n")
        temporary.replace(path)
    finally:
        temporary.unlink(missing_ok=True)


def seal_run(directory: Path, *, source: str, provenance: dict | None = None) -> None:
    """Finalize a launcher-managed run after the runtime and sensor writers have closed."""
    _runtime_files(directory)
    metadata = _json(directory, "metadata.json")
    if _source(metadata) != source or metadata["run_manifest_writer"] != "launcher":
        raise ValueError("run source or writer differs from the launcher")
    _verify_controller_identity(metadata)
    if provenance is not None and (not isinstance(provenance, dict) or source != "node-bridge"):
        raise ValueError("node provenance requires a node-bridge run")
    node = directory / "rail_node.json"
    if os.path.lexists(directory / MANIFEST):
        verify_run(directory)
        if provenance is not None and _json(directory, node.name) != provenance:
            raise ValueError("node provenance differs from the sealed record")
        return
    if provenance is not None:
        if not os.path.lexists(node):
            _write_json(node, provenance)
        elif _json(directory, node.name) != provenance:
            raise ValueError("node provenance differs from the existing record")
    files = {name: _hash(directory, name) for name in sorted(_manifest_files(directory, metadata))}
    _write_json(directory / MANIFEST, {"schema_version": 1, "source": source, "files": files})


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(prog="rvdlab verify", description="Verify recorded file hashes offline.")
    parser.add_argument("directory", metavar="RUN_DIR", type=Path)
    parser.add_argument("--controller-file", metavar="FILE", type=Path,
                        help="compare a controller script or model with the recorded SHA-256 and size")
    parser.add_argument("--parameters-file", metavar="FILE", type=Path,
                        help="compare a parameters file with the recorded SHA-256 and size")
    args = parser.parse_args(argv)
    try:
        result = verify_run(args.directory, controller_file=args.controller_file, parameters_file=args.parameters_file)
    except (ValueError, OSError) as exc:
        print(f"Verification failed: {exc}", file=sys.stderr)
        return 1
    if result.coverage == "legacy-limited":
        print(f"Legacy (limited): verified {result.file_count} runtime files. Node and sensor provenance unknown.")
    else:
        print(f"Sealed: verified {result.file_count} files. Source: {result.source}.")
    if args.controller_file is not None:
        print("Controller file matches the recorded SHA-256 and size.")
    if args.parameters_file is not None:
        print("Parameters file matches the recorded SHA-256 and size.")
    return 0
