function stimulus = PeDriveStimulus(p)
%PEDRIVESTIMULUS 按控制周期准备转矩给定、使能、传感器有效位及控制电阻更新。
% SPDX-License-Identifier: Apache-2.0
    k = (0:399).';
    stimulus = [k*p.T repmat(1.2,size(k)) k>=p.enableAt ...
        63-32*(k==p.dropAt) p.controlRs*(k==3)];
end
