% SPDX-License-Identifier: Apache-2.0
% 由 pe_mbd_debug.m 传入 opt、src 和 parent。只读分析不读入大体积的子步波形。
fprintf('MBD record=%s\n',opt.record);
vars = intersect(who('-file',opt.record),{'p','u','y','D','E','shaft'});
s = load(opt.record,vars{:});
assert(all(isfield(s,{'p','D','E'})),'PE:MbdRecord','缺少 p、D 或 E。');
p = s.p;
D = s.D;
E = s.E;
n = height(E);
assert(strcmpi(which('PeDriveReplayDiff'),fullfile(src,'PeDriveReplayDiff.m')) && ...
    strcmpi(which('PeDriveCatalog'),fullfile(src,'PeDriveCatalog.m')) && ...
    istable(D) && istable(E) && height(D)==n && n>0 && ...
    isequal(D.Properties.VariableNames,PeDriveCatalog('Diag')) && ...
    isequal(E.Properties.VariableNames,PeDriveCatalog('Event')) && ...
    isa(D{:,:},'single') && isa(E{:,:},'uint32'), ...
    'PE:MbdCatalog','观测量类型、行数或列名与本次检出的 C 目录不符，请核对记录版本。');
gap = find(double(E.EVENT)~=(0:n-1).',1);
if ~isempty(gap)
    error('PE:MbdSequence','第 %d 行预期 EVENT=%d，实际为 %d。请核对缺拍或截取范围。',gap,gap-1,E.EVENT(gap));
end
assert(all(E.INSTANCE==1 & E.RAW_IO==p.rawIO & E.SPEED_MODE==p.speedMode), ...
    'PE:MbdProfile','事件与记录中的实例或工况不一致。');
assert(opt.event<n,'PE:MbdEvent','指定 EVENT 超出记录范围 0..%d。',n-1);
hasY = isfield(s,'y');
hasU = isfield(s,'u');
if hasY, assert(isequal(size(s.y),[n 19]),'PE:MbdControl','需要每拍 19 列 control。'); end
if hasU
    assert(isequal(size(s.u),[n 14]) && all(isfinite(s.u),'all'), ...
        'PE:MbdSamples','需要每拍 14 列有限输入。');
end
fprintf('MBD motor=%s version=%d events=%d raw=%d speed=%d T=%.9g s samples=%d control=%d\n',...
    p.meta.motorId,p.meta.parameterVersion,n,p.rawIO,p.speedMode,p.T,hasU,hasY);
if p.rawIO && hasY && n>=100 && isfield(s,'shaft')
    fprintf('MBD tail=100 iq_mean=%.8g A torque_mean=%.8g Nm\n',...
        mean(s.y(end-99:end,9)),mean(s.shaft(end-99:end,2)));
end
[recordDir,base] = fileparts(opt.record);
ref = opt.reference;
if strcmp(opt.mode,'inspect')
    sibling = fullfile(recordDir,[base '.isr.csv']);
    if isempty(ref) && isfile(sibling), ref = sibling; end
else
    assert(hasU,'PE:MbdSamples','缺少原始 u，不能以诊断量重建输入。可用原始 .txt 单独回放。');
    motor = find(strcmp(p.meta.motorId,{'DTPPMSM_01','DTPPMSM_02'}),1);
    assert(~isempty(motor),'PE:MbdMotor','记录中的 Motor ID 未识别。');
    if strcmp(opt.mode,'replay')
        assert(isfolder(parent),'PE:MbdHost','缺少 Simulink 主机构建目录。');
        recordDir = tempname(parent);
        mkdir(recordDir);
        base = 'replay';
    end
    samples = fullfile(recordDir,[base '.txt']);
    ref = fullfile(recordDir,[base '.isr.csv']);
    fid = fopen(samples,'wt');
    assert(fid>=0,'PE:MbdInput','无法创建本轮输入文件。');
    fprintf(fid,[repmat('%.17g ',1,size(s.u,2)-1) '%.17g\n'],s.u.');
    fclose(fid);
    args = [double(p.speedMode) double(p.boardTiming) p.exitTripAt];
    kind = '--isr';
    if p.rawIO
        kind = '--raw';
        args = [args p.adcMissAt p.rdcTimeoutAt p.rdcFaultAt p.badZeroAt p.adcCal(:).'];
    end
    options = [sprintf('%d %s',motor,kind) sprintf(' %.17g',args)];
    fprintf('MBD replay=%s samples=%s\n',options,samples);
    cmd = sprintf('pwsh -NoProfile -File "%s" -Target Simulink -Samples "%s" -Options "%s" -Output "%s"',...
        fullfile(opt.scripts,'replay.ps1'),samples,options,ref);
    [status,log] = system(cmd);
    assert(status==0 && isfile(ref),'PE:MbdReplay','PC 回放未完成。%s',log);
end

% 对齐依据是 EVENT。ADC 校正记录仅有 D、E，此时不能声称验证了 control。
actual = [double(D{:,:}) double(E{:,:})];
keys = [D.Properties.VariableNames E.Properties.VariableNames];
columns = 20:19+width(D)+width(E);
if hasY
    actual = [double(s.y) actual];
    keys = [cellstr(compose('control_%d',1:19)) keys];
    columns = [1:19 columns];
end
assert(all(isfinite(actual),'all'),'PE:MbdFinite','仿真记录含非有限输出。');
first = [];
if ~isempty(ref)
    fprintf('MBD reference=%s\n',ref);
    pc = readmatrix(ref,'FileType','text','Delimiter',',','NumHeaderLines',0);
    assert(isequal(size(pc),[n columns(end)]) && all(isfinite(pc),'all'), ...
        'PE:MbdShape','PC 回放应为 %d 行 %d 列有限值，请核对文件类型及完整性。',n,columns(end));
    pc = pc(:,columns);
    gap = find(pc(:,strcmp(keys,'EVENT'))~=double(E.EVENT),1);
    if ~isempty(gap)
        error('PE:MbdAlignment','第 %d 行无法对齐，Simulink EVENT=%d，PC EVENT=%.17g。',...
            gap,E.EVENT(gap),pc(gap,strcmp(keys,'EVENT')));
    end
    [delta,mismatch] = PeDriveReplayDiff(actual,pc,width(E),hasY);
    first = find(any(mismatch,2),1);
    if isempty(first)
        fprintf('MBD comparison=MATCH events=%d columns=%d max_abs=%.9g\n',n,width(actual),max(delta,[],'all'));
    else
        col = find(mismatch(first,:),1);
        fprintf('MBD comparison=DIFF EVENT=%d key=%s sim=%.17g pc=%.17g\n',...
            E.EVENT(first),keys{col},actual(first,col),pc(first,col));
    end
else
    fprintf('MBD comparison=NOT_RUN 未提供配套 .isr.csv，仅分析仿真记录。\n');
end
fault = find(E.FAULTS~=0,1);
if ~isempty(fault)
    fprintf('MBD first_fault EVENT=%d FAULTS=%u EXIT_TRIP_PHASE_MASK=%d\n',E.EVENT(fault),E.FAULTS(fault),E.EXIT_TRIP_PHASE_MASK(fault));
end
% 首次差异、首次故障和指定事件分别保留上下文，故障注入本身不判为失配。
focus = unique([first(:);fault(:);find(double(E.EVENT)==opt.event)]);
if isempty(focus), focus = n; end
for row = focus.'
    ix = max(1,row-1):min(n,row+1);
    fprintf('MBD context EVENT=%u\n',E.EVENT(row));
    context = E(ix,{'EVENT','SAMPLE','MODE','FAULTS','CUR_LOOP_CALLED','CUR_INT_COMMIT','PWM_REQ_VALID','EXIT_TRIP_PHASE_MASK','LOAD_ID'});
    if hasY, context.PERMIT = s.y(ix,7); end
    disp(context);
    if p.speedMode
        disp([E(ix,{'EVENT','SPEED_DUE','SPEED_CALLED','SPEED_UPDATED','SPEED_CTRL_VALID','CUR_CMD_VALID','TORQUE_ORIGIN'}) ...
            D(ix,{'SPEED_FBK','SPEED_NOW','TORQUE_HOLD','TORQUE_READ'})]);
    end
    if p.rawIO
        disp(E(ix,{'EVENT','ADC_READY','ADC_MISSES','ZERO_COUNT','ZERO_READY','ZERO_REASON','RDC_STATUS','RDC_FLAGS'}));
    end
    if ~isempty(first) && row==first
        disp(table(E.EVENT(ix),actual(ix,col),pc(ix,col),'VariableNames',{'EVENT','Simulink','PC'}));
    end
    if isequal(row,first) || opt.event==double(E.EVENT(row))
        for axis = ["MD" "MQ" "DD" "DQ"]
            fields = ["I_REF_" "I_FBK_" "U_PI_PRE_SAT_" "U_FF_" "U_CMD_" "INT_OLD_" "INT_CAND_" "INT_STATE_"] + axis;
            disp([E(ix,{'EVENT'}) D(ix,fields)]);
        end
    end
end
if ~isempty(first), error('PE:MbdDiff','同帧输出不一致，见 comparison=DIFF 和首个差异的上下文。'); end
