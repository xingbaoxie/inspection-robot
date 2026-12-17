"""Fetch a frozen route into the local deployment store without starting the executor."""
import argparse
import json
import os
from pathlib import Path
import re

from inspection_robot_bridge.platform_cloud_client import PlatformCloudClient
from inspection_robot_bridge.platform_store import DeploymentStore


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("deployment_id")
    parser.add_argument("--store", required=True, type=Path)
    args = parser.parse_args()
    if not re.fullmatch(r"[a-zA-Z0-9_-]{1,128}", args.deployment_id):
        parser.error("invalid deployment ID")
    if not os.environ.get("INSPECTION_CLOUD_ROBOT_TOKEN"):
        os.environ["INSPECTION_CLOUD_ROBOT_TOKEN"] = Path(os.environ["INSPECTION_ROBOT_DEVICE_TOKEN_FILE"]).read_text().strip()
    store = DeploymentStore(args.store)
    client = PlatformCloudClient(store, None, os.environ["INSPECTION_ROBOT_DEVICE_ID"], "")
    if not client.configured:
        parser.error("configure the HTTPS Bridge, CA and device credential")
    result = client.download_deployment(args.deployment_id)
    print(json.dumps({key: result[key] for key in ("deploymentId", "state", "idempotent", "routePath", "mapYamlPath")}))


if __name__ == "__main__":
    main()
