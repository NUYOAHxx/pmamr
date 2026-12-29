"""Saved scene groups are presentation metadata, never a draft or a revision."""

import json
import sqlite3
import tempfile
import unittest
from contextlib import closing
from pathlib import Path

from studio.projects import FAB, SITE, Draft, Projects


class ProjectGroups(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        home = Path(temp.name).resolve()
        self.store = Projects(home, home / "runs", [FAB, SITE])
        self.fab, self.site = self.store.sources

    def test_rename_keeps_all_ids_revisions_order_and_independent_editing(self):
        draft = self.store.template(self.fab)["draft"]
        a, b, c = [self.store.save(draft.model_copy(update={"name": name}))
                   for name in ("一号", "二号", "三号")]
        renamed = draft.model_copy(update={"name": "当前项目"})
        self.store.save(renamed, a["id"], 1)
        before = self.store.db.read_bytes()
        rows = self.store.list()
        self.assertEqual([(p["id"], p["revision"]) for p in rows],
                         [(a["id"], 2), (c["id"], 1), (b["id"], 1)])
        self.assertEqual(len({p["group_id"] for p in rows}), 1)
        self.assertEqual([p["draft"]["name"] for p in rows], ["当前项目", "三号", "二号"])
        for p in rows:
            self.assertNotIn("group_id", p["draft"])
            self.assertEqual(Draft.model_validate(p["draft"]), self.store.saved_draft(p["id"], p["revision"]))
        self.assertEqual(self.store.list(), rows)
        self.assertEqual(self.store.db.read_bytes(), before)

        # Editing a non-leading member must not affect its former siblings.
        changed = b["draft"].model_copy(update={"goal": (4.5, 6., 0.)})
        self.store.save(changed, b["id"], 1)
        edited, first, last = self.store.list()
        self.assertEqual((edited["id"], edited["revision"]), (b["id"], 2))
        self.assertNotEqual(edited.get("group_id"), first["group_id"])
        self.assertEqual(first["group_id"], last["group_id"])
        self.assertEqual([first, last], rows[:2])
        self.assertEqual(self.store.versions(b["id"])[1]["draft"], rows[2]["draft"])

    def test_only_root_name_is_ignored_even_for_legacy_fields(self):
        # Saved JSON can predate the current Draft schema. Preserve unknown
        # fields, nested names and list order instead of supplying defaults.
        base = dict(source=self.fab, robot_plan={"name": "A", "drive": True},
                    stops=[{"id": "A"}, {"id": "B"}], nav_tuning={"gain": 1.0})
        cases = {
            "first": base,
            "reordered": dict(reversed(list(base.items())), robot_plan={"drive": True, "name": "A"}),
            "other_map": dict(base, source=self.site),
            "other_slice": dict(base, source="slice-test"),
            "nested_name": dict(base, robot_plan={"name": "B", "drive": True}),
            "reverse": dict(base, stops=base["stops"][::-1]),
            "tuning": dict(base, nav_tuning={"gain": 1.0001}),
            "extra": dict(base, legacy_option=None),
            "no_source": dict(base, source=""),
            "also_no_source": dict(base, source=""),
        }
        records = [(key, 1, json.dumps(dict(value, name=key))) for key, value in cases.items()]
        with closing(sqlite3.connect(self.store.db)) as db, db:
            db.executemany("INSERT INTO projects VALUES (?,?,?)", records)
            db.executemany("INSERT INTO revisions VALUES (?,?,?)", records)
            db.executemany("INSERT INTO trash VALUES (?,?,?)", records[:2])
        rows = self.store.list()
        self.assertEqual([p["id"] for p in rows], list(reversed(cases)))
        self.assertEqual(rows[-1]["group_id"], rows[-2]["group_id"])
        self.assertEqual(len({p.get("group_id", p["id"]) for p in rows}), len(cases) - 1)
        self.assertEqual(self.store.list(archived=True), [
            {"id": key, "revision": rev, "draft": json.loads(raw)}
            for key, rev, raw in reversed(records[:2])
        ])

    def test_empty_and_single_project_keep_existing_list_shape(self):
        self.assertEqual(self.store.list(), [])
        saved = self.store.save(self.store.template(self.fab)["draft"])
        self.assertEqual(self.store.list(), self.store.versions(saved["id"]))
