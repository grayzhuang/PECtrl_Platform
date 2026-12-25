function stimulus = PeDriveStimulus(p)
%PEDRIVESTIMULUS 按控制周期准备转矩或转速、使能、有效位及控制电阻更新。
% SPDX-License-Identifier: Apache-2.0
    k = (0:double(p.count)-1).';
    assert(~p.rawIO || (p.boardTiming && ~p.delayed && p.controlRs==0), ...
        'PE:RawProfile','原始码工况使用过零装载，停机改阻值和额外半拍延迟请选 Ideal。');
    stimulus = [k*p.T repmat(p.target,size(k)) k>=p.enableAt ...
        63-32*(k==p.dropAt) p.controlRs*(k==3)];
end
