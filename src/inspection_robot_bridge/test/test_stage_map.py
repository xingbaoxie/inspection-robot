import hashlib
import io
import json
from pathlib import Path
import struct
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "scripts"))
from stage_map import stage_map


def test_stage_map_preserves_last_selection_on_corrupt_download(tmp_path, monkeypatch):
    token = tmp_path / "device"
    token.write_text("test-device-key")
    monkeypatch.setenv("INSPECTION_ROBOT_DEVICE_TOKEN_FILE", str(token))
    monkeypatch.setenv("INSPECTION_CLOUD_BASE_URL", "https://device.test")
    monkeypatch.delenv("INSPECTION_CLOUD_CA_FILE", raising=False)
    pgm = b"P5\n2 2\n255\n" + bytes([0, 254, 205, 0])
    yaml = b"image: room.pgm\nresolution: 0.05\norigin: [1, 2, 0]\nfree_thresh: 0.196\noccupied_thresh: 0.65\n"
    manifest = dict(id="map_room", filesReady=True, status="AVAILABLE",
                    width=2, height=2, pgmName="room.pgm", yamlName="room.yaml",
                    pgmSha256=hashlib.sha256(pgm).hexdigest(), yamlSha256=hashlib.sha256(yaml).hexdigest())
    parts = dict(manifest=json.dumps(manifest).encode(), yaml=yaml, pgm=pgm)
    requests = []

    def fetch(request, **kwargs):
        assert request.get_header("Authorization") == "Bearer test-device-key"
        part = request.full_url.split("/")[-1]
        requests.append(part)
        return io.BytesIO(parts[part])

    monkeypatch.setattr("stage_map.urllib.request.urlopen", fetch)
    root = tmp_path / "navigation"
    original = tmp_path / "mapping" / "save"
    original.mkdir(parents=True)
    saved_yaml, saved_pgm = original / "room.yaml", original / "room.pgm"
    saved_yaml.write_bytes(yaml)
    saved_pgm.write_bytes(pgm)
    saved_maps = lambda asset: [(saved_yaml, saved_pgm)] if asset == "map_room" else []
    selected = stage_map(root, "map_room", saved_maps)
    grid = struct.pack("<IIfddd", 2, 2, .05, 1, 2, 0) + bytes([255, 100, 100, 0])
    assert selected["gridSha256"] == hashlib.sha256(grid).hexdigest()
    assert requests == ["manifest"]

    saved_pgm.unlink()
    requests.clear()
    assert stage_map(root, "map_room", saved_maps) == selected
    assert requests == ["manifest"]

    staged_pgm = root / "map_room/room.pgm"
    staged_pgm.write_bytes(b"corrupt cache")
    requests.clear()
    assert stage_map(root, "map_room", saved_maps) == selected
    assert requests == ["manifest", "yaml", "pgm"]

    saved_pgm.write_bytes(b"corrupt original")
    staged_pgm.write_bytes(b"corrupt cache")
    requests.clear()
    parts["pgm"] += b"changed"
    with pytest.raises(ValueError, match="MAP_FILE_MISMATCH"):
        stage_map(root, "map_room", saved_maps)
    assert requests == ["manifest", "yaml", "pgm"]
    assert json.loads((root / "selected.json").read_bytes()) == selected
    assert staged_pgm.read_bytes() == b"corrupt cache"
