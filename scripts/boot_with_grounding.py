#!/usr/bin/env python3
"""Own the optional loopback grounding adapter for the lifetime of this boot."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import urllib.request

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('-f', '--manifest', default='robonix_manifest.local.yaml')
    args = parser.parse_args()
    config = Path(os.environ.get('PIPER_GROUNDING_CONFIG', str(ROOT/'config/manipulation/pixel_grounding.local.yaml'))).resolve()
    children = []
    stopping = False

    def stop(signum, frame):
        nonlocal stopping
        stopping = True
        # Terminate robot boot first, then this launcher's auxiliary process.
        for child in reversed(children):
            if child.poll() is None:
                child.send_signal(signal.SIGTERM)

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    try:
        if config.is_file():
            python = ROOT/'tools/pixel_grounding/rbnx-build/venv/bin/python'
            if not python.is_file():
                raise RuntimeError('Build the optional adapter: bash tools/pixel_grounding/build.sh')
            # Own this process only. Never stop another listener on the port.
            child = subprocess.Popen([str(python), '-m', 'uvicorn', 'tools.pixel_grounding.grounding_proxy:app',
                                      '--host', '127.0.0.1', '--port', '17862', '--no-access-log'],
                                     cwd=ROOT, env={**os.environ, 'PIPER_GROUNDING_CONFIG': str(config)})
            children.append(child)
            for _ in range(50):
                if stopping or child.poll() is not None:
                    raise RuntimeError('Optional grounding adapter exited before startup')
                try:
                    with urllib.request.urlopen('http://127.0.0.1:17862/health', timeout=.2) as response:
                        healthy = json.load(response).get('adapter') == 'commonSkill-pixel-grounding'
                    if healthy:
                        # A concurrent listener must not mask our process failing
                        # to bind. Confirm our child remains alive after startup.
                        time.sleep(.1)
                        if child.poll() is not None:
                            raise RuntimeError('Grounding port already owned by another process')
                        break
                except OSError:
                    pass
                time.sleep(.1)
            else:
                raise RuntimeError('Grounding adapter health check timed out')
        boot = subprocess.Popen(['rbnx', 'boot', '-f', args.manifest, '--no-update-check', '--verbose'], cwd=ROOT)
        children.append(boot)
        while boot.poll() is None:
            if len(children) == 2 and children[0].poll() is not None:
                raise RuntimeError('Grounding adapter stopped; shutting down this robot boot')
            time.sleep(.2)
        return boot.returncode
    finally:
        stop(signal.SIGTERM, None)
        for child in reversed(children):
            try:
                child.wait(timeout=15)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()


if __name__ == '__main__':
    raise SystemExit(main())
