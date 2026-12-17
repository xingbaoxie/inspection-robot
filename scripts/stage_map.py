"""Verify and stage a platform map, reusing matching local files when available."""
import hashlib
import io
import json
import math
import os
from pathlib import Path
import re
import ssl
import struct
import tempfile
import urllib.request

from PIL import Image
import yaml


YAML_LIMIT = 1024 * 1024
PGM_LIMIT = 100 * 1024 * 1024


def matching_files(paths, asset):
    files = []
    for path, kind, limit in zip(paths, ("yaml", "pgm"), (YAML_LIMIT, PGM_LIMIT)):
        try:
            with path.open("rb") as handle:
                data = handle.read(limit + 1)
        except OSError:
            return None
        if len(data) > limit or hashlib.sha256(data).hexdigest() != asset[kind + "Sha256"]:
            return None
        files.append(data)
    return files[0], files[1]


def stage_map(root, asset_id, saved_maps=None, log=None):
    if not re.fullmatch(r"map_[a-zA-Z0-9_]+", asset_id):
        raise ValueError("INVALID_MAP_ID")
    base = os.environ["INSPECTION_CLOUD_BASE_URL"].rstrip("/")
    if not base.startswith(("https://", "http://") if os.getenv("INSPECTION_CLOUD_ALLOW_HTTP") == "1" else "https://"):
        raise ValueError("HTTPS_REQUIRED")
    tls = ssl.create_default_context(cafile=os.environ.get("INSPECTION_CLOUD_CA_FILE") or None) if base.startswith("https://") else None
    token = Path(os.environ["INSPECTION_ROBOT_DEVICE_TOKEN_FILE"]).read_text().strip()

    def fetch(part, limit):
        request = urllib.request.Request(f"{base}/robot-api/v1/maps/{asset_id}/{part}",
                                         headers={"Authorization": "Bearer " + token})
        with urllib.request.urlopen(request, context=tls, timeout=20) as response:
            data = response.read(limit + 1)
        if len(data) > limit:
            raise ValueError("MAP_FILE_TOO_LARGE")
        return data

    asset = json.loads(fetch("manifest", 65536))
    if asset.get("id") != asset_id or not asset.get("filesReady") or asset.get("status") != "AVAILABLE":
        raise ValueError("MAP_NOT_READY")
    image_name = asset["pgmName"]
    if Path(image_name).name != image_name or not image_name.lower().endswith(".pgm"):
        raise ValueError("UNSUPPORTED_MAP_FORMAT")
    directory = root / asset_id
    cache_paths = (directory / "navigation_map.yaml", directory / image_name)
    files = matching_files(cache_paths, asset)
    source = "navigation_cache"
    legacy_yaml = asset["yamlName"]
    if not files and legacy_yaml != cache_paths[0].name and re.fullmatch(r"[\w-]+\.yaml", legacy_yaml, re.ASCII):
        files = matching_files((directory / legacy_yaml, cache_paths[1]), asset)
    if not files and saved_maps:
        source = "mapping_save"
        for paths in saved_maps(asset_id):
            files = matching_files(paths, asset)
            if files:
                break
    if files:
        raw, pgm = files
    else:
        source = "platform_download"
        raw = fetch("yaml", YAML_LIMIT)
        pgm = fetch("pgm", PGM_LIMIT)
    if hashlib.sha256(raw).hexdigest() != asset["yamlSha256"] or hashlib.sha256(pgm).hexdigest() != asset["pgmSha256"]:
        raise ValueError("MAP_FILE_MISMATCH")
    meta = yaml.safe_load(raw)
    image_name = meta["image"]
    if (Path(image_name).name != image_name or not image_name.lower().endswith(".pgm")
            or image_name != asset["pgmName"] or meta.get("mode", "trinary") != "trinary"):
        raise ValueError("UNSUPPORTED_MAP_FORMAT")
    with Image.open(io.BytesIO(pgm)) as image:
        width, height = image.size
        if (image.format != "PPM" or image.mode != "L" or width * height > 32_000_000
                or (width, height) != (asset["width"], asset["height"])):
            raise ValueError("INVALID_GRAYMAP")
        pixels = image.transpose(getattr(Image, "Transpose", Image).FLIP_TOP_BOTTOM).tobytes()
    free, occupied = float(meta["free_thresh"]), float(meta["occupied_thresh"])
    lookup = []
    for grey in range(256):
        value = (grey if int(meta.get("negate", 0)) else 255 - grey) / 255
        lookup.append(100 if value > occupied else 0 if value < free else 255)
    x, y, yaw = meta["origin"]
    # Match OccupancyGrid's quaternion-to-yaw conversion in the observer.
    qz, qw = math.sin(yaw / 2), math.cos(yaw / 2)
    angle = math.atan2(2 * qw * qz, 1 - 2 * qz * qz)
    geometry = struct.pack("<IIfddd", width, height, meta["resolution"], x, y, angle)
    selected = dict(assetId=asset_id, name="navigation_map", image=image_name,
                    displayName=asset["yamlName"], yamlSha256=asset["yamlSha256"], pgmSha256=asset["pgmSha256"],
                    gridSha256=hashlib.sha256(geometry + pixels.translate(bytes(lookup))).hexdigest())
    root.mkdir(parents=True, exist_ok=True)
    # Existing saved versions used their own basename. Keep them readable while selecting.
    directory.mkdir(exist_ok=True)
    for path, data in [(directory/image_name, pgm), (directory/"navigation_map.yaml", raw),
                       (root/"selected.json", json.dumps(selected).encode())]:
        with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as tmp:
            try:
                tmp.write(data)
                tmp.flush()
                os.fsync(tmp.fileno())
            except BaseException:
                Path(tmp.name).unlink(missing_ok=True)
                raise
        os.replace(tmp.name, path)
    if log:
        log(f"map staged asset_id={asset_id} source={source}")
    return selected
