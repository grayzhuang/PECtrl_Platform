function folder = TestPeDrive()
%TESTPEDRIVE 在 Windows 上复用刚构建的 MSVC Release 库，验证双三相闭环和逐拍回放。
% SPDX-License-Identifier: Apache-2.0
    src = fileparts(mfilename('fullpath'));
    root = fileparts(fileparts(src));
    name = 'PeDualHarness';
    assert(~bdIsLoaded(name) && ~mislocked('pe_drive_sfun'), 'PE:Busy', '试验模型或模块正在使用。');
    bin = fullfile(root,'Build','pc','Release');
    tool = fullfile(root,'A09_Tools','TestPc.ps1');
    [status,log] = system(sprintf('pwsh -NoProfile -File "%s"',tool));
    assert(status==0,'PE:Build','PC build failed %s',log);
    parent = fullfile(root,'Build','Simulink');
    if ~isfolder(parent), mkdir(parent); end
    folder = tempname(parent);
    mkdir(folder);
    previous = pwd;
    restore = onCleanup(@() cd(previous));
    cd(folder);
    includes = {'A00_Products/DTP','A01_BSW','A02_ASW','A03_ControlLib',...
        'A04_Interface','A05_RTE','A06_Simulation/PC'};
    flags = cellfun(@(d) ['-I' fullfile(root,d)],includes,'UniformOutput',false);
    libs = {'pe_drive_pc','pe_drive_rte','pe_drive','pe_services','pe_dtp_config','pe_control'};
    paths = cellfun(@(s) fullfile(bin,[s '.lib']),libs,'UniformOutput',false);
    clear pe_drive_sfun
    mex('-R2018a',flags{:},fullfile(src,'pe_drive_sfun.c'),paths{:});
    p = readMotor(root,bin,1);
    new_system(name);
    closeModel = onCleanup(@() close_system(name,0));
    set_param(name,'Solver','FixedStepDiscrete','FixedStep',num2str(p.T,17),...
        'StopTime',num2str(399*p.T,17),'ReturnWorkspaceOutputs','on');
    ws = get_param(name,'ModelWorkspace');
    assignin(ws,'plant',p);
    assignin(ws,'motorId',1);
    add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function',...
        [name '/Dual PMSM'],'FunctionName','PeDualPlant','Parameters','plant',...
        'Position',[90 100 265 175]);
    add_block('built-in/S-Function',[name '/C99 drive'],'FunctionName','pe_drive_sfun',...
        'Parameters','motorId','Position',[390 100 555 175]);
    add_block('simulink/Sinks/To Workspace',[name '/Samples'],'VariableName','samples',...
        'SaveFormat','Array','Position',[394 25 545 58]);
    add_block('simulink/Sinks/To Workspace',[name '/Control'],'VariableName','control',...
        'SaveFormat','Array','Position',[658 119 776 155]);
    add_line(name,'Dual PMSM/1','C99 drive/1','autorouting','on');
    add_line(name,'Dual PMSM/1','Samples/1','autorouting','on');
    add_line(name,'C99 drive/1','Control/1','autorouting','on');
    add_line(name,'C99 drive/1','Dual PMSM/1','autorouting','on');
    save_system(name,fullfile(folder,[name '.slx']));
    % 换机 A→B→A，改变对象电阻，W 相失效，分开或同时改阻值，半拍延迟。
    ids = [1 2 1 1 1 1 1 1 1];
    for n = 1:numel(ids)
        p = readMotor(root,bin,ids(n));
        expected = p.rs;
        if n==4, p.rs = 1.1*p.rs; end
        if n==5, p.dropAt = 250; end
        if n==6 || n==8
            p.controlRs = 0.115;
            p.enableAt = 4;
            expected = p.controlRs;
        end
        if n==7 || n==8, p.rs = 1.2*p.rs; end
        if n==9, p.delayed = true; end
        assignin(ws,'plant',p);
        assignin(ws,'motorId',ids(n));
        result = sim(name);
        u = result.samples;
        y = result.control;
        assert(isequal(size(u),[400 11]) && isequal(size(y),[400 19]));
        assert(all(isfinite(y),'all') && all(y(1:p.enableAt+1,7)==0));
        assert(all(y(p.enableAt+2:min(400,p.dropAt),7)==1) && all(y(1:min(400,p.dropAt),16)==0));
        assert(all(single(y(4:end,19))==single(expected)) && all(y(1:3,17)==1));
        assert(all(y(4:end,17)==1+(p.controlRs>0)));
        if n==1, first = y; end
        if n==3, assert(isequal(first,y)); end
        if n==5
            assert(all(y(251:end,7)==0) && y(251,16)==2 && all(y(251,12:15)==0));
        else
            assert(all(abs(y(end-19:end,9)-2)<0.05) && all(abs(y(end-19:end,10:11))<0.02,'all'));
        end
        file = sprintf('case%d',n);
        fid = fopen([file '.txt'],'wt');
        assert(fid>=0);
        fprintf(fid,[repmat('%.17g ',1,10) '%.17g\n'],u.');
        fclose(fid);
        replay = fullfile(bin,'pe_replay.exe');
        cmd = sprintf('"%s" %d < %s.txt > %s.csv',replay,ids(n),file,file);
        [status,log] = system(cmd);
        assert(status==0,'PE:Replay','PC replay failed %s',log);
        ref = readmatrix([file '.csv']);
        assert(isequal(size(y),size(ref)));
        err = max(abs(ref-y),[],'all');
        assert(isequal(y(:,[7 16:18]),ref(:,[7 16:18])) && err<1e-6,...
            'PE:Mismatch','Replay error %.9g',err);
        save([file '.mat'],'u','y','p','err');
        fprintf('case=%d motor=%d rows=%d max_error=%.9g iq=%.6g dm=%.6g fault=%d\n',...
            n,ids(n),size(y,1),err,y(end,9),max(abs(y(:,10:11)),[],'all'),y(end,16));
    end
    fprintf('PeDualHarness PASS %s\n',folder);
end

function p = readMotor(root,bin,id)
    label = sprintf('DTPPMSM_%02d',id);
    file = fullfile(root,'Build','Parameters',label,'MotorParam.json');
    [status,reference] = system(sprintf('"%s" %s',fullfile(bin,'pe_export_motor.exe'),label));
    raw = fileread(file);
    % 按本次编译器输出逐字符核对，重复键、额外字段和过期快照均拒绝。
    assert(status==0 && strcmp(erase(raw,char(13)),erase(reference,char(13))),...
        'PE:Snapshot','电机快照与本次构建不一致。');
    m = jsondecode(raw);
    assert(strcmp(m.meta.motorId,label) && strcmp(m.meta.snapshotType,'default') && ...
        strcmp(m.meta.motorType,'DTPPMSM') && m.meta.schemaVersion==2 && ...
        m.meta.parameterVersion>0 && m.configuration.phaseCount==6 && ...
        m.configuration.windingCount==2 && strcmp(m.units.Rs,'Ohm') && ...
        strcmp(m.units.Psif,'Wb') && strcmp(m.units.J,'kg*m^2'));
    p.T = m.configuration.periodUs*1e-6;
    p.pairs = m.configuration.polePairs;
    p.axes = [0; deg2rad(m.configuration.windingShiftDeg)] + (0:2)*2*pi/3;
    p.dc = m.configuration.busV(:);
    p.rs = m.electrical.Rs;
    p.flux = m.electrical.Psif;
    p.inertia = m.mechanical.J;
    p.dropAt = inf;
    p.enableAt = 3;
    p.controlRs = 0;
    p.delayed = false;
    p.meta = m.meta;
    e = m.electrical;
    switch e.inductanceBasis
        case 'modal'
            p.ld = modalPair(e.LdMu,e.LdDelta);
            p.lq = modalPair(e.LqMu,e.LqDelta);
        case 'selfMutual'
            p.ld = [e.LdSelf e.Md; e.Md e.LdSelf];
            p.lq = [e.LqSelf e.Mq; e.Mq e.LqSelf];
        otherwise
            error('PE:Basis','电感基准无效。');
    end
    assert(all(eig(p.ld)>0) && all(eig(p.lq)>0));
end

function pair = modalPair(common,differential)
    a = (common+differential)/2;
    b = (common-differential)/2;
    pair = [a b;b a];
end
