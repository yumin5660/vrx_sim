#!/usr/bin/env python3
"""Jev (TypeSafe System One) connectivity test via OpenRouter.

Usage: python3 jev_ping.py [model ...]   (default: jev-1.14 jev-latest)
Key is read from env OPENROUTER_API_KEY only (never stored in the repo).
"""
import json
import os
import sys
import time

import requests

URL = "https://openrouter.ai/api/v1/systemone"

STATE = {
    "leg": "obstacle",
    "time_in_mode_s": 62.0,
    "progress": {"dist_10s_m": 0.4, "dist_to_exit_gate_m": 18.2},
    "speed_mps": 0.15,
    "route_flips_30s": 6,
    "nearest_obstacle": {"range_m": 2.1, "bearing_deg": -10},
}

QUESTIONS = {
    "stuck": {
        "type": "noul",
        "instructions": "Is the boat trapped in a local minimum, judging from "
                        "`progress` and `route_flips_30s`?",
        "criteria": {"true": "little progress while the route keeps flipping",
                     "false": "making steady progress toward the gate"},
    },
    "action": {
        "type": "choice",
        "instructions": "Best recovery action for the local planner now.",
        "criteria": {"continue": "keep the current plan",
                     "back_off": "reverse a few meters, then replan",
                     "replan": "clear the local map and replan",
                     "next_gate": "switch target to the exit gate"},
    },
    "risk": {
        "type": "score",
        "instructions": "Collision risk given `nearest_obstacle` and `speed_mps`.",
        "criteria": ["low", "medium", "high"],
    },
}


def call(model, state, questions):
    t0 = time.monotonic()
    r = requests.post(
        URL,
        headers={"Authorization": f"Bearer {os.environ['OPENROUTER_API_KEY']}",
                 "Content-Type": "application/json"},
        json={"model": model, "state": state, "questions": questions},
        timeout=10.0,
    )
    return r, (time.monotonic() - t0) * 1000.0


def main():
    if not os.environ.get("OPENROUTER_API_KEY"):
        sys.exit("OPENROUTER_API_KEY not set")
    models = sys.argv[1:] or ["jev-1.14", "jev-latest"]
    for model in models:
        for label, state in (("state=str", json.dumps(STATE)), ("state=obj", STATE)):
            print(f"\n=== {model}  {label}")
            try:
                r, ms = call(model, state, QUESTIONS)
            except requests.RequestException as e:
                print("  request error:", e)
                continue
            print(f"  HTTP {r.status_code}  {ms:.0f} ms")
            try:
                body = r.json()
            except ValueError:
                print("  non-JSON:", r.text[:400])
                continue
            if r.status_code != 200:
                print("  ", json.dumps(body, ensure_ascii=False)[:600])
                continue
            print("  model:", body.get("model"), " usage:", body.get("usage"))
            for name, a in body.get("answers", {}).items():
                print(f"  {name}: {json.dumps(a, ensure_ascii=False)}")


if __name__ == "__main__":
    main()
