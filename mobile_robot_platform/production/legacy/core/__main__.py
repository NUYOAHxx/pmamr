"""Read-only fixture validation, run from the platform root."""
import argparse

from .config import ConfigError, load_manifest


def main():
    parser = argparse.ArgumentParser(description="校验合成配置，不执行导航或仿真")
    parser.add_argument("command", choices=["validate"])
    parser.add_argument("--manifest", required=True, action="append")
    args = parser.parse_args()
    for name in args.manifest:
        try:
            config = load_manifest(name)
        except ConfigError as error:
            parser.error(str(error))
        print(f"{name}  {config.dataset}  {config.vehicle.drive}  "
              f"{len(config.mission.goals)} goals  {config.vehicle.envelope}")


if __name__ == "__main__":
    main()
