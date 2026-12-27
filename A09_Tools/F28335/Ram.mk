# SPDX-License-Identifier: Apache-2.0
# 只包裹 CCS 的正常构建。清理和单文件编译仍使用原生规则。
ifeq ($(MAKECMDGOALS),all)
SHELL := cmd.exe
.PHONY: all
all:
	+@pwsh -NoLogo -NoProfile -NonInteractive -File ../../../../A09_Tools/F28335/Build.ps1 -Make "$(MAKE)"
else
include makefile
endif
