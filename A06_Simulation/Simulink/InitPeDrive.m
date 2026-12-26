function [plant,stimulus,motorId] = InitPeDrive(motorId,profile)
%INITPEDRIVE 从公开 C 配置快照初始化模型工作区。默认工况为第一台电机空载。
% SPDX-License-Identifier: Apache-2.0
    if nargin==0, motorId = 1; end
    if nargin<2, profile = 'F28335'; end
    profile = validatestring(profile,{'F28335','Ideal'});
    validateattributes(motorId,{'numeric'},{'scalar','integer','>=',1,'<=',2});
    root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
    bin = fullfile(root,'Build','Simulink','Host','Win64','bin','Release');
    assert(isfile(fullfile(bin,'pe_export_motor.exe')),'PE:Host','请先初始化仿真主机依赖。');
    plant = readMotor(bin,motorId);
    plant.rawIO = strcmp(profile,'F28335');
    plant.boardTiming = plant.rawIO;
    plant.adcMissAt = -1;
    plant.rdcTimeoutAt = -1;
    plant.rdcFaultAt = -1;
    plant.badZeroAt = -1;
    % 只在原始帧启动时读取，依次为手动零码、手动倍率的选择位，零码和倍率。
    plant.adcCal = [0 0 0 1];
    plant.count = 400;
    if plant.rawIO
        % 120 ms 自检等待、1000 个无流样本、复核进入待机，随后给一次启动沿。
        plant.enableAt = round(0.120/plant.T)+1000+2;
        plant.count = plant.enableAt+1+400;
    end
    if nargout>1, stimulus = PeDriveStimulus(plant); end
end

function p = readMotor(bin,id)
    label = sprintf('DTPPMSM_%02d',id);
    file = fullfile(fileparts(fileparts(bin)),'Parameters',label,'MotorParam.json');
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
    p.step = p.T/20;
    p.pairs = m.configuration.polePairs;
    p.shiftDeg = m.configuration.windingShiftDeg;
    p.loadNm = 0;
    p.dc = m.configuration.busV(:);
    p.rs = m.electrical.Rs;
    p.flux = m.electrical.Psif;
    p.inertia = m.mechanical.J;
    p.dropAt = inf;
    p.enableAt = 3;
    p.controlRs = 0;
    p.speedMode = false;      % 开启后给定单位改为 r/min
    p.target = 1.2;           % 默认外部转矩，N·m
    p.exitTripAt = -1;        % 交接后跳闸的事件号，负值禁用
    p.overrunAt = -1;         % 退出复核超期的事件号，负值禁用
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
