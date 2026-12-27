function [delta,mismatch] = PeDriveReplayDiff(actual,reference,eventCount,hasControl)
%PEDRIVEREPLAYDIFF 仅用于回放验证。两侧均按 [可选控制量，诊断量，事件量] 排列。
% SPDX-License-Identifier: Apache-2.0
    assert(isequal(size(actual),size(reference)) && all(isfinite(actual),'all') && ...
        all(isfinite(reference),'all'),'PE:ReplayData','两侧须为相同尺寸的有限值。');
    last = size(actual,2)-eventCount;
    exact = last+1:size(actual,2);
    if hasControl
        exact = [7 16:18 exact];
    end
    delta = abs(actual-reference);
    mismatch = delta>=1e-6;
    mismatch(:,exact) = delta(:,exact)~=0;
end
