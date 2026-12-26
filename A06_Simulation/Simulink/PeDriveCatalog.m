function [names,units] = PeDriveCatalog(port,varargin)
%PEDRIVECATALOG 从 C 端口目录取得列名与单位，或按测点名查 Selector 的一基下标。
% PeDriveCatalog('Diag','INT_OLD_MQ','INT_CAND_MQ','INT_STATE_MQ')
% SPDX-License-Identifier: Apache-2.0
    header = fullfile(fileparts(mfilename('fullpath')),'..','PC','pe_isr_host.h');
    code = fileread(header);
    switch port
        case 'Diag'
            entries = regexp(code,'(?m)^\s*PE_DIAG_(\w+),\s*/\* (\w+) \*/','tokens');
            channels = vertcat(entries{:});
            names = channels(:,1).';
            units = strrep(channels(:,2).','rad_s','rad/s');
            units = strrep(units,'V_code','V/code');
        case 'Event'
            entries = regexp(code,'(?m)^\s*PE_EVT_(\w+),','tokens');
            names = [entries{:}];
            units = repmat({''},size(names));
            units(endsWith(names,'_US')) = {'us'};
        otherwise
            error('PE:Port','未知观测端口 %s。',port);
    end
    assert(~isempty(names) && numel(unique(names))==numel(names),'PE:Catalog','测点目录为空或存在重名。');
    if nargin>1
        [found,index] = ismember(varargin,names);
        assert(all(found),'PE:Channel','%s 测点不存在，请检查 C 目录与 Selector。',port);
        names = index;
        units = units(index);
    end
end
