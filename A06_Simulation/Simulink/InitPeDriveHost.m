function InitPeDriveHost()
%INITPEDRIVEHOST 加载模型前准备 C Caller 静态库、回放工具和参数快照。
% SPDX-License-Identifier: Apache-2.0
    root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
    tool = fullfile(root,'A09_Tools','BuildPeDrive.ps1');
    [status,log] = system(sprintf('pwsh -NoProfile -File "%s"',tool));
    assert(status==0,'PE:Build','仿真主机依赖构建失败。\n%s',log);
end
