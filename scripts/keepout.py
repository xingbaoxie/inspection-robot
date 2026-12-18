"""Build an immutable, session-scoped Nav2 keepout configuration from a frozen route."""
import hashlib
import json
import math
import struct
from pathlib import Path

import yaml

from generate_keepout_mask import make_pixels, mask_yaml
from inspection_robot_bridge.patrol_route_store import validate_route_map_binding


def configured_radius(config):
    """Envelope used by a centre-based planner; W09 checks it against the body."""
    radii = []
    for layer in ("global_costmap", "local_costmap"):
        params = config[layer][layer]["ros__parameters"]
        footprint = params.get("footprint")
        if isinstance(footprint, str):
            footprint = yaml.safe_load(footprint)
        radius = max(math.hypot(x, y) for x, y in footprint) if footprint else float(params["robot_radius"])
        padding = float(params.get("footprint_padding", 0.01))
        if not all(math.isfinite(v) for v in (radius, padding)) or radius <= 0 or padding < 0:
            raise ValueError("KEEPOUT_INVALID_FOOTPRINT")
        # Nav2 pads each polygon coordinate separately, including polygon corners.
        radii.append(radius + math.sqrt(2) * padding)
    return max(radii)


def redirect_controller(folder, vendor, teb=None):
    from fixed_path import LIBRARY, install_controller
    folder.mkdir(parents=True, exist_ok=True)
    if teb is None:
        teb = yaml.safe_load((vendor / "config/nav2_controller_teb.yaml").read_text())
    if LIBRARY.is_file():
        install_controller(teb)
    (folder / "teb.yaml").write_text(yaml.safe_dump(teb, sort_keys=False))
    # Preserve vendor components/remappings. Only redirect exact, known include/config paths.
    def adapt(source, replacements):
        content = source.read_text()
        for old, new in replacements:
            if content.count(old) != 1:
                raise ValueError("KEEPOUT_VENDOR_LAYOUT_CHANGED: " + source.name)
            content = content.replace(old, new)
        target = folder / source.name
        target.write_text(content)
        return str(target)
    includes = vendor / "launch/include"
    base = adapt(includes / "navigation_base.launch.py", [("parameters=[controller_param]", f"parameters=[{str(folder/'teb.yaml')!r}]")])
    bringup = adapt(includes / "bringup.launch.py", [
        ("os.path.join(navigation_package_path, 'launch/include/navigation_base.launch.py')", repr(base))])
    return bringup


def prepare(folder, deployment, selected, vendor, command):
    manifest = deployment["manifest"]
    raw = Path(deployment["routePath"]).read_bytes()
    digest = hashlib.sha256(raw).hexdigest()
    if (digest != manifest["routeContentSha256"] or manifest["mapAssetId"] != selected["assetId"]
            or manifest["mapImageSha256"] != selected["pgmSha256"]
            or hashlib.sha256(Path(deployment["mapYamlPath"]).read_bytes()).hexdigest() != selected["yamlSha256"]):
        raise ValueError("KEEPOUT_VERSION_MISMATCH")
    route = validate_route_map_binding(json.loads(raw), deployment["mapYamlPath"])
    if route.get("version") != 3:
        raise ValueError("KEEPOUT_MAP_BINDING_REQUIRED")
    grid = route["map"]
    if grid["image_sha256"] != selected["pgmSha256"]:
        raise ValueError("KEEPOUT_VERSION_MISMATCH")
    if abs(grid["origin"][2]) > 1e-9:
        raise ValueError("KEEPOUT_ROTATED_GRID_UNSUPPORTED")
    zones = [zone for zone in route["keepout_zones"] if zone["enabled"]]
    width, height, res = grid["width"], grid["height"], grid["resolution"]
    left, bottom, _ = grid["origin"]
    if any(not (left <= v["x"] <= left + width * res and bottom <= v["y"] <= bottom + height * res)
           for z in zones for v in z["polygon"]):
        raise ValueError("KEEPOUT_OUTSIDE_MAP")
    if width * height > 32_000_000:
        raise ValueError("KEEPOUT_MAP_TOO_LARGE")
    config = yaml.safe_load((vendor / "config/nav2_params.yaml").read_text())
    # Keep the existing 22 cm exclusion margin when the factory planner uses a 10 cm radius.
    radius = max(0.22, configured_radius(config))
    # Cover a cell intersecting a polygon even if its centre lies just outside.
    padding = {z["id"]: radius + z["mask_padding_m"] + res / math.sqrt(2) for z in zones}
    pixels = make_pixels(width, height, res, grid["origin"], zones, padding) if zones else bytes(width * height)
    if zones and not any(pixels):
        raise ValueError("KEEPOUT_OUTSIDE_MAP")
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "mask.pgm").write_bytes(f"P5\n{width} {height}\n255\n".encode() + pixels)
    (folder / "mask.yaml").write_text(yaml.safe_dump(mask_yaml("mask.pgm", res, grid["origin"])))
    topic = "/rosorin_keepout/s_" + hashlib.sha256(str(folder).encode()).hexdigest()[:24]
    teb = yaml.safe_load((vendor / "config/nav2_controller_teb.yaml").read_text())
    for layer in ("global_costmap", "local_costmap"):
        params = config[layer][layer]["ros__parameters"]
        if "rosorin_keepout" in params:
            raise ValueError("KEEPOUT_NAME_CONFLICT")
        params.setdefault("filters", []).append("rosorin_keepout")
        params["rosorin_keepout"] = {"plugin": "nav2_costmap_2d::KeepoutFilter", "enabled": True,
                                     "filter_info_topic": topic + "/info"}
    # The vendor's ControllerServer receives a separate TEB file.
    if "local_costmap" in teb:
        raise ValueError("KEEPOUT_CONTROLLER_LAYOUT_CHANGED")
    teb["local_costmap"] = config["local_costmap"]
    (folder / "params.yaml").write_text(yaml.safe_dump(config, sort_keys=False))
    entry = redirect_controller(folder, vendor, teb)
    args = [a for a in command[3:] if not a.startswith("params_file:=")] + ["params_file:=" + str(folder / "params.yaml")]
    mask = b"".join(pixels[i:i + width] for i in range(len(pixels) - width, -1, -width))
    geometry = struct.pack("<IIfddd", width, height, res, *grid["origin"])
    binding = dict(maskSha=hashlib.sha256(geometry + mask).hexdigest(), routeSha=digest, topic=topic, zones=len(zones), configuredEnvelopeM=radius, entry=entry, arguments=args)
    (folder / "binding.json").write_text(json.dumps(binding))
    return ["ros2", "launch", str(Path(__file__).with_name("keepout.launch.py")),
            "bundle:=" + str(folder)], binding


def filters_connected(node, topic):
    def endpoints(items):
        return {(p.node_namespace.rstrip("/") + "/" + p.node_name) for p in items}
    for suffix, publisher in (("/info", "/rosorin_filter_info"), ("/mask", "/rosorin_mask_server")):
        name = topic + suffix
        pubs = node.get_publishers_info_by_topic(name)
        if len(pubs) != 1 or endpoints(pubs) != {publisher}:
            return False
        if not {"/global_costmap/global_costmap", "/local_costmap/local_costmap"} <= endpoints(node.get_subscriptions_info_by_topic(name)):
            return False
    return True
