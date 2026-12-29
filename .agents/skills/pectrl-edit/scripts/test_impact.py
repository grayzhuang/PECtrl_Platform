# SPDX-License-Identifier: Apache-2.0
"""用实际源码的内存副本核对控制库引用、分派和 TI 中断识别，不改动被审文件。"""
import unittest
from unittest.mock import patch

import impact


class ImpactTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.files = impact.sources()

    def check_change(self, file, old, new, case):
        self.assertEqual(self.files[file].count(old), 1)
        changed = dict(self.files)
        changed[file] = changed[file].replace(old, new)
        report = impact.inspect(changed)
        self.assertEqual(report["status"], "REVIEW")
        self.assertIn(case, "\n".join(report["review"]))

    def test_current(self):
        report = impact.inspect(self.files)
        self.assertEqual(report["status"], "INFO", report["review"] + report["fail"])
        self.assertEqual([item["case"] for item in report["multi_instance_cases"]],
                         ["independent", "isolation"])

    def test_pi_source_directory(self):
        # 即使接口名和端口都没变，导入脚本退回旧目录也应判为待复核。
        self.check_change(impact.IMPORTER, "fullfile(root, 'A03_ControlLib', 'Common', 'Regulator')",
                          "fullfile(root, 'A03_ControlLib')", "Common")

    def test_control_includes(self):
        test = "A07_Tests/Unit/ControlLib/Test_Ctrl_Lib.c"
        for path, old, new in [
            (impact.DTP, "Common/Regulator/PI_Reg_Internal.h", "PI_Reg_Internal.h"),
            (impact.LOOP, "Common/Regulator/PI_Reg.h", "PI_Reg.h"),
            ("A04_Interface/Drive_IO.h", "DTP_PMSM/DTP_PMSM_Ctrl.h", "DTP_Ctrl.h"),
            ("A03_ControlLib/Common/Signal/Sig_Proc.h", "Common/Math/Math_Const.h", "Math_Const.h"),
            (test, '#include "Common/Filter/LPF.h"', '/*\n#include "Common/Filter/LPF.h"\n*/'),
        ]:
            with self.subTest(path=path):
                self.check_change(path, old, new, path)

    def test_control_names(self):
        # 同目录短名、跨目录路径及注释均合法。不同目录的同名对象仍会混淆目标清单。
        files = dict(self.files)
        files[impact.PI] += '\n/*\n#include "DTP_Ctrl.h"\n*/\n'
        review = []
        impact.check_control_headers(files, review)
        self.assertEqual(review, [])
        files["A03_ControlLib/DTP/pi_reg.c"] = ""
        impact.check_control_headers(files, review)
        self.assertIn(impact.PI, "\n".join(review))

    def test_current_ref(self):
        # 断开公开引用入口，其他电流路径仍然存在，不能用它们代替这条调用链。
        self.check_change(impact.DTP,
                          "return Cur_Ctrl_Staged_Step(Mtr, Gain, Ref, Fbk, Omega_Elec, Integral_Old, Out);",
                          "return false;", "Cur_Ctrl_By_Ref_Step")

    def test_phase_unconditional(self):
        line = 'pe_case(phase_coefficients Unit "ControlLib;Transform" test_control phase_coefficients)'
        for flag in ("PE_UNIT_TEST", "PE_INTEGRATION_TEST"):
            with self.subTest(flag=flag):
                self.check_change(impact.CMAKE, line, f"if({flag})\n    {line}\nendif()", "phase_coefficients")

    def test_registration(self):
        for old, new, case in [
            ("if(PE_INTEGRATION_TEST)", "if(PE_UNIT_TEST)", "board_start"),
            ("test_drive speed)", "test_drive timing)", "speed"),
            ("test_com commands)", "test_drive commands)", "board_commands"),
            ("Integration/Drive/Test_Drive_Motion.c", "", "speed"),
            ("test_control diagnostic)", "test_control signal)", "diagnostic"),
            ("../" + impact.BOARD, "", "board_start"),
        ]:
            with self.subTest(old=old):
                self.check_change(impact.CMAKE, old, new, case)

    def test_dispatch(self):
        board = "A07_Tests/Integration/BSW/Test_F28335_Drv.c"
        for file, old, new, case in [
            (impact.DRIVE_TEST, "return Test_Spd();", "return Test_Motion_Feedback();", "speed"),
            (impact.DRIVE_TEST, "return Test_Spd();",
             'return Test_Spd(); if (!strcmp(Case_Name,"speed")) return Test_Spd();', "speed"),
            (impact.DRIVE_TEST, "Test_Admission() || Test_Reg_Rst()",
             "Test_Reg_Rst() || Test_Admission()", "admission"),
            (impact.DRIVE_TEST, "return Test_Spd();", "/* return Test_Spd(); */ return 0;", "speed"),
            (board, "return Test_Trips();", "return Test_PWM();", "f28335_trips"),
            (board, 'is_Clk_Conflict = !strcmp(Case_Name, "clock_conflict");',
             "is_Clk_Conflict = false;", "board_clock_conflict"),
            (impact.BOARD, "#define main IT_Board_Start", "#define main Other", "board_start"),
        ]:
            with self.subTest(old=old):
                self.check_change(file, old, new, case)

        # 两个选择串和入口名称都正确，绕过共用初始化时仍要检出。
        body = self.files[board]
        start = body.rindex("#if PE_INTEGRATION_TEST")
        stop = body.index("#endif", start) + len("#endif")
        self.check_change(board, body[start:stop],
                          'if (!strcmp(Case_Name,"board")) return IT_Board_Start();'
                          'if (!strcmp(Case_Name,"clock_conflict")) return IT_Board_Start();',
                          "board_clock_conflict")

    def test_dispatch_reference(self):
        with patch.object(impact, "DISPATCH", impact.DISPATCH.with_suffix(".missing")):
            report = impact.inspect(self.files)
        self.assertEqual(report["status"], "REVIEW")
        self.assertIn("dispatch.csv", "\n".join(report["review"]))

    def test_interrupts(self):
        for name, callee in [("eCAN0_ISR", "F28335_CAN_Read"), ("ePWM_ISR", "F28335_Drv_Acquire")]:
            with self.subTest(name=name):
                sites = impact.inspect(self.files, name)["references"]
                self.assertEqual([r["kind"] for r in sites if r["file"] == impact.BOARD],
                                 ["definition", "reference"])
                self.assertIn("declaration", [r["kind"] for r in sites])
                self.check_caller(callee, name)
        self.check_caller("F28335_CAN_Send", "Background_Step")

    def check_caller(self, callee, caller):
        sites = impact.inspect(self.files, callee)["references"]
        self.assertEqual([r.get("caller") for r in sites
                          if r["file"] == impact.BOARD and r["kind"] == "call"], [caller])


if __name__ == "__main__":
    unittest.main()
