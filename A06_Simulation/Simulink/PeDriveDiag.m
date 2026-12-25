function [D,E] = PeDriveDiag(out)
%PEDRIVEDIAG 按本次 C 枚举解码整机的算法量、事件和标志，每行对应一次 PWM 中断。
% [D,E] = PeDriveDiag(sim('PeDualHarness'));  plot(E.EVENT,D.I_FBK_MQ)
% SPDX-License-Identifier: Apache-2.0
    [channels,units] = PeDriveCatalog('Diag');
    [flags,flagUnits] = PeDriveCatalog('Event');
    x = out.Diag;
    y = out.Event;
    assert(isa(x,'single') && isa(y,'uint32') && size(x,1)==size(y,1) && ...
        size(x,2)==numel(channels) && size(y,2)==numel(flags), ...
        'PE:Catalog','Diag 或 Event 端口类型、长度与 C 目录不符。');
    D = array2table(x,'VariableNames',channels);
    D.Properties.VariableUnits = units;
    E = array2table(y,'VariableNames',flags);
    E.Properties.VariableUnits = flagUnits;
    D.Properties.Description = 'PWM ISR / Diag';
    E.Properties.Description = 'PWM ISR / Event';
end
