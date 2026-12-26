% SPDX-License-Identifier: Apache-2.0
% 由 mbd.ps1 启动。inspect 和 replay 都不加载模型或触发主机构建。
opt = jsondecode(getenv('PECTRL_MBD_OPTIONS'));
src = fullfile(opt.root,'A06_Simulation','Simulink');
parent = fullfile(opt.root,'Build','Simulink');
fprintf('MBD mode=%s MATLAB=%s root=%s\n',opt.mode,version('-release'),opt.root);
if ismember(opt.mode,{'run','regression'})
    project = openProject(fullfile(opt.root,'PECtrl_Platform.prj'));
    model = 'PeDualHarness';
    assert(strcmpi(project.RootFolder,opt.root) && ...
        strcmpi(which('TestPeDrive'),fullfile(src,'TestPeDrive.m')), ...
        'PE:MbdPath','请核对工程和 TestPeDrive 的来源。');
    if ~bdIsLoaded(model), load_system(fullfile(src,[model '.slx'])); end
    assert(strcmpi(get_param(model,'FileName'),fullfile(src,[model '.slx'])) && ...
        strcmp(get_param(model,'SimulationStatus'),'stopped') && ...
        strcmp(get_param(model,'FastRestart'),'off') && strcmp(get_param(model,'Dirty'),'off'), ...
        'PE:MbdModel','模型来源、运行状态、快速重启或未保存状态不符。');
    if strcmp(opt.mode,'regression')
        results = TestPeDrive();
        fprintf('MBD regression=PASS folder=%s\n',results);
        return
    end

    % 复用 TestPeDrive 的工况与端口。所有覆盖值只对本次仿真生效。
    profile = 'F28335';
    if ismember(opt.scenario,{'ideal','speed'}), profile = 'Ideal'; end
    id = opt.motor;
    p = InitPeDrive(id,profile);
    if strcmp(opt.scenario,'speed')
        p.speedMode = true;
        p.target = 50;
        p.exitTripAt = 31;
        p.count = 40;
    elseif ~ismember(opt.scenario,{'ideal','f28335'})
        fields = {'adcMissAt','rdcTimeoutAt','rdcFaultAt','badZeroAt','exitTripAt'};
        events = [2240 2240 2240 1220 2200];
        index = find(strcmpi(opt.scenario,fields),1);
        p.(fields{index}) = events(index);
        p.count = events(index)+5;
        if strcmpi(opt.scenario,'rdcTimeoutAt'), p.speedMode = true; p.target = 12; end
    end
    in = Simulink.SimulationInput(model);
    in = in.setVariable('plant',p,'Workspace',model);
    in = in.setVariable('motorId',id,'Workspace',model);
    in = in.setVariable('stimulus',PeDriveStimulus(p),'Workspace',model);
    bridge = validatestring(opt.bridge,{'Switching','Average'});
    in = in.setBlockParameter([model '/Plant'],'BridgeMode',bridge);
    if strcmp(bridge,'Switching')
        steps = 400;
        deadUs = 1 + double(p.rawIO);
        in = in.setBlockParameter([model '/Plant'],'PwmSteps',num2str(steps));
        in = in.setBlockParameter([model '/Plant'],'DeadTimeUs',num2str(deadUs));
    end
    in = in.setModelParameter('StopTime','(plant.count-1)*plant.T');
    fprintf('MBD case=%s motor=%d bridge=%s events=%d\n',opt.scenario,id,bridge,p.count);
    out = sim(in);
    [D,E] = PeDriveDiag(out);
    u = out.samples;
    y = out.control;
    shaft = out.shaft;
    assert(height(E)==p.count,'PE:MbdCount','实际事件数不符合本次工况。');
    folder = tempname(parent);
    mkdir(folder);
    scenario = opt.scenario;
    opt.record = fullfile(folder,[scenario '.mat']);
    if strcmp(bridge,'Switching')
        pwm = out.pwm;
        phase = out.phase;
        save(opt.record,'p','u','y','D','E','shaft','scenario','bridge','pwm','phase','steps','deadUs','-v7.3');
    else
        save(opt.record,'p','u','y','D','E','shaft','scenario','bridge');
    end
else
    addpath(src);
end
run(fullfile(opt.scripts,'pe_mbd_trace.m'));
