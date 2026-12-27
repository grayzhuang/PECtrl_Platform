# SPDX-License-Identifier: Apache-2.0
"""在临时源码副本上验证状态审核能找出漏项。"""
from pathlib import Path
import shutil
import sys
from tempfile import TemporaryDirectory
import unittest

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "A09_Tools"))
import StateAudit as audit


class StateAuditTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        tmp = TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        cls.root = Path(tmp.name).resolve()
        for name in audit.sources(ROOT):
            (cls.root / name).parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(ROOT / name, cls.root / name)
        shutil.copytree(ROOT / "A07_Tests/Mock", cls.root / "A07_Tests/Mock")
        cls.records, cls.base = cls.inventory()

    @classmethod
    def inventory(cls):
        files = audit.sources(cls.root)
        return audit.collect(audit.parse(cls.root, files, "formal"), files)

    def mutate(self, file, anchor, change):
        path = self.root / file
        data = path.read_bytes()
        self.addCleanup(path.write_bytes, data)
        self.assertEqual(data.count(anchor), 1)
        path.write_bytes(data.replace(anchor, change))
        return self.inventory()

    def test_added_delay(self):
        records, info = self.mutate("A02_ASW/Drive_Ctrl.h", b"PeSpeed speed;",
                                    b"PeSpeed speed; float delay[2];")
        self.assertNotEqual(info["fields"], self.base["fields"])
        for i in range(2):
            self.assertEqual(audit.header(records).count(f"control.delay[{i}] != 0"), 2)
        self.assertEqual(info["write"], self.base["write"])

    def test_feedback_without_contract(self):
        records, info = self.mutate("A02_ASW/Drive_Ctrl.h", b"PeMotionState motion;",
                                    b"PeMotionState motion; float tracked_rpm;")
        self.assertEqual(audit.header(records), audit.header(self.records))
        self.assertNotEqual(audit.seals({"formal": info})["formal"]["fields"],
                            audit.seals({"formal": self.base})["formal"]["fields"])

    def test_foreign_pointer(self):
        records, _ = self.mutate("A02_ASW/Drive_Ctrl.h", b"PeSpeed speed;",
                                 b"PeSpeed speed; float *history;")
        with self.assertRaisesRegex(ValueError, "history"):
            audit.header(records)

    def probe(self, statement):
        # 只在临时副本追加探针，避免把生产函数的名字和赋值拼写当作验收条件。
        path = self.root / "A02_ASW/StateProbe.c"
        self.addCleanup(path.unlink)
        path.write_text('#include "Drive_Ctrl.h"\nvoid probe(PeDrive *state) { ' +
                        statement + ' }\n', encoding="utf-8")
        _, info = self.inventory()
        return info

    def test_unlatched_exit(self):
        info = self.probe("if (!state->instance) { state->mode = PE_FAILURE; return; }")
        for key in ("write", "exit"):
            self.assertNotEqual(info[key], self.base[key])
        self.assertTrue(any("probe" in x and "PE_FAILURE" in x for x in info["write"]))

    def test_hidden_storage_and_overwrite(self):
        info = self.probe("static float held; float *p = &held; *p = 1; "
                          "__builtin_memset(state, 0, sizeof(*state));")
        for key in ("storage", "pointer", "address", "write", "transfer"):
            self.assertNotEqual(info[key], self.base.get(key, []), key)

    def test_group_assignment(self):
        info = self.probe("state->control = (PeMotorCtrlState){0};")
        self.assertTrue(any("probe" in x and "state->control" in x for x in info["write"]))


if __name__ == "__main__":
    unittest.main()
