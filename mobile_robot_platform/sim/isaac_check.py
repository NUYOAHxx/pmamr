"""Standalone Kit smoke test. Run only with the Isaac Sim Python launcher."""
import argparse
import sys

from core import load_manifest
from .vehicle_usd import build_stage, BASE


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", required=True)
    args = parser.parse_args()
    cfg = load_manifest(args.manifest)
    # Do not forward our CLI options to Kit.
    sys.argv[1:] = []
    from isaacsim import SimulationApp
    app = SimulationApp({"headless": True})
    try:
        import omni.usd
        from pxr import UsdPhysics
        model = build_stage(cfg.vehicle, mode=cfg.profile.mode)
        context = omni.usd.get_context()
        context.new_stage()
        app.update()
        stage = context.get_stage()
        stage.GetRootLayer().TransferContent(model.GetRootLayer())
        app.update()
        errors = stage.GetCompositionErrors()
        box = UsdPhysics.CollisionAPI(stage.GetPrimAtPath(BASE+"/center/envelope"))
        if errors or not box or not box.GetCollisionEnabledAttr().Get():
            raise RuntimeError(f"vehicle load failed: {errors}")
        print("USD_LOAD_OK", cfg.vehicle.source, cfg.vehicle.drive, stage.GetDefaultPrim().GetPath())
    finally:
        app.close()


if __name__ == "__main__":
    main()
