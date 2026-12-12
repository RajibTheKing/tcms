"""Configuration: every node reads the YAML file named by $TCMS_CONFIG."""
import os

import yaml


def load_config():
    with open(os.environ["TCMS_CONFIG"], encoding="utf-8") as f:
        return yaml.safe_load(f)


def load_sensor(name):
    return next(s for s in load_config()["sensors"] if s["name"] == name)
