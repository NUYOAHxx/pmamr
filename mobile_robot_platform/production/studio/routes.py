"""Adapt editable profiles to the headless route compiler."""
from vehicle_core import routes


def single(path, raw, draft, plan, root, *, visits=None):
    robot = {key: raw[key] for key in ("robot", "vehicle", "navigation", "start_center_map")}
    robot["nav_tuning"] = raw.get("nav_tuning", {})
    folder = root.parent / ".studio-scenes" / root.name if root else None
    return routes.compile_visits(path,raw,plan,[robot],[draft.route.model_dump(mode="json")],
                                 [dict(priority=1)],root,folder=folder, visits_out=visits)
