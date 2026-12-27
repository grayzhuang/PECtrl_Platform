function folder = TestPeReferences()
%TESTPEREFERENCES 用相同 C 控制器及对象在 Simulink 重放绕组和 Buck。
% 先运行 TestPc.ps1，使用同一版本的静态库和 CSV。
% SPDX-License-Identifier: Apache-2.0
    src = fileparts(mfilename('fullpath'));
    root = fileparts(fileparts(src));
    bin = fullfile(root,'Build','pc','Release');
    parent = fullfile(root,'Build','Simulink');
    if ~isfolder(parent), mkdir(parent); end
    folder = tempname(parent);
    mkdir(folder);
    previous = pwd;
    restore = onCleanup(@() cd(previous));
    cd(folder);
    names = {'PeWindingHarness','PeBuckHarness'};
    assert(~bdIsLoaded(names{1}) && ~bdIsLoaded(names{2}),'PE:Busy','同名模型已打开。');
    clear pe_reference_sfun
    mex('-R2018a','-output','pe_reference_sfun',['-I' fullfile(root,'A02_ASW')],['-I' fullfile(root,'A04_Interface')],...
        ['-I' fullfile(root,'A06_Simulation','PC')],fullfile(src,'Ref_SFun.c'),...
        fullfile(root,'A06_Simulation','PC','Loop_Plant.c'),...
        fullfile(bin,'pe_asw.lib'),fullfile(bin,'pe_control.lib'));
    checkLoop(names{1},folder,fullfile(root,'Build','pc','winding.csv'),0,100e-6,1200);
    checkLoop(names{2},folder,fullfile(root,'Build','pc','buck.csv'),1,20e-6,6000);
    fprintf('References PASS %s\n',folder);
end

function checkLoop(name,folder,file,buck,period,count)
    ref = readmatrix(file,'NumHeaderLines',1);
    assert(isequal(size(ref),[count 4]));
    new_system(name);
    closeModel = onCleanup(@() close_system(name,0));
    set_param(name,'SaveTime','on','TimeSaveName','tout','Solver','FixedStepDiscrete','FixedStep',num2str(period,17),...
        'StopTime',num2str((count-1)*period,17),'ReturnWorkspaceOutputs','on');
    add_block('built-in/Constant',[name '/Reference'],'Value',num2str(ref(1,2)),...
        'SampleTime',num2str(period,17),'Position',[55 85 115 125]);
    add_block('built-in/S-Function',[name '/PI and plant'],'FunctionName','pe_reference_sfun',...
        'Parameters',num2str(buck),'Position',[195 70 365 140]);
    add_block('simulink/Sinks/To Workspace',[name '/Output'],'VariableName','trace',...
        'SaveFormat','Array','MaxDataPoints','inf','Position',[440 85 550 125]);
    add_line(name,'Reference/1','PI and plant/1');
    add_line(name,'PI and plant/1','Output/1');
    save_system(name,fullfile(folder,[name '.slx']));
    out = sim(name);
    trace = out.trace;
    assert(isequal(size(trace),[count 3]));
    % 独立初值与显式欧拉参考。Buck 的输出电容在第二次更新才看到电感电流。
    if buck
        first = [12 0 0.18];
        y = [0; 0; 20e-6*(20e-6*24*0.18/0.001)/470e-6];
    else
        first = [3 0 7.2];
        y = [0; 0.24; 0.24+100e-6*(2.4*(3-0.24)+0.144-0.6*0.24)/0.003];
    end
    assert(max(abs(trace(1,:)-first)) < 1e-5 && max(abs(trace(1:3,2)-y)) < 1e-5);
    assert(numel(out.tout)==count && max(abs(out.tout(:)-(0:count-1)'*period)) < 1e-12);
    % 结束后重新启动，所有离散状态应从零开始。
    again = sim(name,'StopTime',num2str(2*period,17));
    assert(isequal(again.trace,trace(1:3,:)),'PE:Restart','重启后前 3 拍不同。');
    err = max(abs(trace-ref(:,2:4)),[],1);
    fprintf('%s rows=%d max_error=[%.9g %.9g %.9g]\n',name,count,err);
    assert(isequal(single(trace),single(ref(:,2:4))),'PE:Trace','与 PC 单精度波形不一致。');
    writematrix(trace,fullfile(folder,[name '.csv']));
end
