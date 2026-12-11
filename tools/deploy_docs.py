#!/usr/bin/env python3
"""Build the docs site and deploy it to https://robot-drivers.zacharyyamaoka.com/, behind the Cloudflare Access sign-in.

    python3 tools/deploy_docs.py            # build (--strict), check Access covers the host, deploy, prove the sign-in
    python3 tools/deploy_docs.py --check    # only: does the live page ask for a sign-in?

Undo: `npx --yes wrangler@4.151.0 rollback --name box-robot-drivers` (the previous version), or delete the Worker in
the Cloudflare dashboard.

WHY Cloudflare and not GitHub Pages (vault memory feedback_private_pages_on_cloudflare, Zach 2026-11-25): a private repo's
page goes to <repo>.zacharyyamaoka.com, a static-assets Worker on a Custom Domain, behind the wildcard Access app;
workers_dev and preview_urls stay off (they sit outside Access). The same three guards as blackbox_agent's site.yml:
refuse a host no Access app covers, deploy, then take the Worker down if the page answers 200 without a sign-in.
robot_drivers has no GitHub remote yet, so this runs here, with the token saved by blackbox_agent's
cloudflare_pages.py setup (~/.config/blackbox_agent/cloudflare.json); the token is passed in the environment only.
"""

from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import tempfile
import time
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
HOST = "robot-drivers.zacharyyamaoka.com"
WORKER = "box-robot-drivers"
CONFIG = Path.home() / ".config" / "blackbox_agent" / "cloudflare.json"
WRANGLER = "wrangler@4.151.0"


def credentials() -> tuple[str, str]:
    cfg = json.loads(CONFIG.read_text(encoding="utf-8"))
    return cfg["token"], cfg["account"]


def access_covers(token: str, account: str, host: str = HOST) -> bool:
    req = urllib.request.Request(f"https://api.cloudflare.com/client/v4/accounts/{account}/access/apps?per_page=1000",
                                 headers={"Authorization": "Bearer " + token})
    apps = json.load(urllib.request.urlopen(req, timeout=30)).get("result") or []

    def covers(pattern: str) -> bool:
        p = pattern.strip().lower().rstrip("/")
        if not p or "/" in p:
            return False
        return p == host or (p.startswith("*.") and host.endswith(p[1:]) and host.count(".") == p.count("."))

    names = []
    for app in apps:
        if app.get("type") != "self_hosted":
            continue
        names.append(app.get("domain") or "")
        names += [d.get("uri") or "" for d in app.get("destinations") or [] if d.get("type") == "public"]
        names += app.get("self_hosted_domains") or []
    return any(covers(name) for name in names)


def answer(host: str = HOST) -> tuple[str, str]:
    out = subprocess.run(["curl", "-s", "-o", "/dev/null", "-w", "%{http_code} %{redirect_url}", f"https://{host}/"],
                         capture_output=True, text=True, check=False).stdout
    code, _, where = out.partition(" ")
    return code, where


def asks_for_sign_in(token: str, account: str, *, minutes: float = 3.0) -> bool:
    for _ in range(int(minutes * 12)):
        code, where = answer()
        if code in ("301", "302", "307", "308") and "cloudflareaccess.com" in where:
            print(f"https://{HOST}/ asks for a Cloudflare Access sign-in")
            return True
        if code == "200":
            print(f"https://{HOST}/ answered 200 without a sign-in: deleting the Worker {WORKER}", file=sys.stderr)
            req = urllib.request.Request(
                f"https://api.cloudflare.com/client/v4/accounts/{account}/workers/scripts/{WORKER}?force=true",
                method="DELETE", headers={"Authorization": "Bearer " + token})
            urllib.request.urlopen(req, timeout=30)
            return False
        time.sleep(5)
    print(f"https://{HOST}/ never asked for a sign-in (last answer: {answer()})", file=sys.stderr)
    return False


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    token, account = credentials()
    if args.check:
        return 0 if asks_for_sign_in(token, account, minutes=0.1) else 1
    if not access_covers(token, account):
        print(f"No Cloudflare Access app covers {HOST}: refusing to publish without a sign-in", file=sys.stderr)
        return 1
    env = {**os.environ, "NO_MKDOCS_2_WARNING": "1", "MPLBACKEND": "Agg"}
    subprocess.run(["uv", "run", "--project", str(ROOT), "--group", "docs", "python", "-m", "mkdocs", "build",
                    "--strict", "-q"], cwd=ROOT, env=env, check=True)
    with tempfile.TemporaryDirectory() as scratch:
        config = Path(scratch) / "wrangler.json"
        config.write_text(json.dumps({
            "name": WORKER, "compatibility_date": "2026-11-01",
            "assets": {"directory": str(ROOT / "site"), "html_handling": "auto-trailing-slash"},
            "workers_dev": False, "preview_urls": False,
            "routes": [{"pattern": HOST, "custom_domain": True}]}), encoding="utf-8")
        subprocess.run(["npx", "--yes", WRANGLER, "deploy", "--config", str(config)], cwd=scratch, check=True,
                       env={**os.environ, "CLOUDFLARE_API_TOKEN": token, "CLOUDFLARE_ACCOUNT_ID": account})
    return 0 if asks_for_sign_in(token, account) else 1


if __name__ == "__main__":
    raise SystemExit(main())
