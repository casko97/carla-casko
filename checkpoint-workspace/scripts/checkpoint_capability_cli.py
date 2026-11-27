#!/usr/bin/env python3
"""Inspect an existing CARLA world without changing its settings or ticking it."""
import argparse
import json
from pathlib import Path
import carla
from checkpoint_capability import inspect_checkpoint_capability


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, required=True)
    parser.add_argument('--timeout', type=float, default=30)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    client = carla.Client(args.host, args.port)
    client.set_timeout(args.timeout)
    report = inspect_checkpoint_capability(client.get_world())
    text = json.dumps(report, indent=2, allow_nan=False) + '\n'
    with args.output.open('x', encoding='utf-8') as stream:
        stream.write(text)
    print(text, end='')


if __name__ == '__main__':
    main()
