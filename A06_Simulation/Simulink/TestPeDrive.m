function folder = TestPeDrive()
%TESTPEDRIVE 在工程固定模型上验证双三相平均与开关电路，测试设置仅对本次仿真生效。
% SPDX-License-Identifier: Apache-2.0
    src = fileparts(mfilename('fullpath'));
    root = fileparts(fileparts(src));
    name = 'PeDualHarness';
    % 持有清理对象，退出或断言失败时只关闭本次测试加载的模型。
    harness = loadTestModel(src,name); %#ok<NASGU>
    probe = loadTestModel(src,'PePlantProbe'); %#ok<NASGU>
    checkController(name);
    bin = fullfile(root,'Build','Simulink','Host','Win64','bin','Release');
    tool = fullfile(root,'A09_Tools','TestPc.ps1');
    [status,log] = system(sprintf('pwsh -NoProfile -File "%s"',tool));
    assert(status==0,'PE:Build','PC build failed %s',log);
    parent = fullfile(root,'Build','Simulink');
    if ~isfolder(parent), mkdir(parent); end
    folder = tempname(parent);
    mkdir(folder);
    runCases(name,bin,folder);
    checkCircuit(InitPeDrive(2));
    runSwitching(name,bin,folder);
    fprintf('PeDualHarness PASS %s\n',folder);
end

function checkController(name)
    controller = [name '/Controller'];
    loop = [controller '/RTE/ASW/MtrCtrl/CurCtrl/CurLoop'];
    assert(isempty(find_system(controller,'BlockType','S-Function')) && ...
        isscalar(find_system(loop,'SearchDepth',1,'BlockType','EnablePort')),...
        'PE:Architecture','检查分层控制器和电流调节使能路径。');
    callers = find_system(controller,'BlockType','CCaller');
    functions = get_param(callers,'FunctionName');
    stages = {'sample','schedule','check','state','speed','command','guard','angles',...
        'forward','decouple','inverse','modulate','commit','finish','latch','submit','publish'};
    assert(all(ismember(strcat('pe_sim_',stages),functions)),...
        'PE:Stages','控制器缺少分层调用。');
    for axis = {'Md','Mq','Dd','Dq'}
        block = [loop '/Four axis PI/' axis{1} ' PI'];
        ports = get_param(block,'Ports');
        assert(strcmp(get_param(block,'FunctionName'),'pe_pi_step') && ...
            isequal(ports(1:2),[6 3]),'PE:PI','%s 轴 PI 函数或端口映射错误。',axis{1});
    end
end

function guard = loadTestModel(src,name)
    path = fullfile(src,[name '.slx']);
    guard = [];
    if ~bdIsLoaded(name)
        load_system(path);
        guard = onCleanup(@() close_system(name,0));
    end
    assert(strcmpi(get_param(name,'FileName'),path),'PE:Shadow',...
        '已打开其他位置的 %s，请关闭旧模型后重试。',name);
    assert(strcmp(get_param(name,'SimulationStatus'),'stopped') && ...
        strcmp(get_param(name,'FastRestart'),'off'),'PE:Busy','请先停止 %s 并退出快速重启。',name);
end

function in = driveCase(name,p,id)
    in = Simulink.SimulationInput(name);
    in = in.setVariable('plant',p,'Workspace',name);
    in = in.setVariable('motorId',id,'Workspace',name);
    in = in.setVariable('stimulus',PeDriveStimulus(p),'Workspace',name);
end

function runCases(name,bin,folder)
    % 换机 A→B→A，改变对象电阻，W 相采样失效，分开或同时改阻值，半拍延迟。
    ids = [1 2 1 1 1 1 1 1 1];
    for n = 1:numel(ids)
        p = InitPeDrive(ids(n));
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
        in = driveCase(name,p,ids(n));
        in = in.setBlockParameter([name '/Plant'],'BridgeMode','Average');
        in = in.setModelParameter('StopTime','399*plant.T');
        result = sim(in);
        u = result.samples;
        y = result.control;
        shaft = result.shaft;
        assert(isequal(size(u),[400 11]) && isequal(size(y),[400 19]) && isequal(size(shaft),[400 2]));
        assert(all(isfinite([u shaft]),'all') && all([u(1,1:7) shaft(1,:)]==0));
        assert(max(abs(sum(u(:,1:3),2)))<1e-8 && max(abs(sum(u(:,4:6),2)))<1e-8,...
            'PE:Neutral','悬浮星点的三相电流和超差。');
        assert(all(isfinite(y),'all') && all(y(1:p.enableAt+1,7)==0));
        assert(all(y(p.enableAt+2:min(400,p.dropAt),7)==1) && all(y(1:min(400,p.dropAt),16)==0));
        assert(all(single(y(4:end,19))==single(expected)) && all(y(1:3,17)==1));
        assert(all(y(4:end,17)==1+(p.controlRs>0)));
        if n==1
            first = [u y shaft];
            firstIq = y(6,9);
            % 零速下首拍 2 V 施加于共模电感，允许电阻压降及积分误差。
            assert(abs(firstIq-2*p.T/sum(p.lq(1,:)))<0.005);
        end
        if n==3, assert(isequal(first,[u y shaft])); end
        if n==9, assert(abs(y(6,9)/firstIq-0.5)<0.02); end
        if n==5
            assert(all(y(251:end,7)==0) && y(251,16)==2 && all(y(251,12:15)==0));
            assert(shaft(251,2)>1 && abs(shaft(end,2))<0.01 && u(end,7)>u(251,7),...
                'PE:Coast','门极封锁后应继续求解转子运动与续流。');
        else
            assert(all(abs(y(end-19:end,9)-2)<0.05) && all(abs(y(end-19:end,10:11))<0.02,'all'));
            assert(shaft(end,1)>0 && abs(shaft(end,2)-1.2)<0.05);
        end
        file = fullfile(folder,sprintf('case%d',n));
        err = checkReplay(bin,ids(n),file,u,y);
        save([file '.mat'],'u','y','p','shaft','err');
        fprintf('case=%d motor=%d rows=%d max_error=%.9g iq=%.6g dm=%.6g fault=%d\n',...
            n,ids(n),size(y,1),err,y(end,9),max(abs(y(:,10:11)),[],'all'),y(end,16));
    end
end

function runSwitching(name,bin,folder)
    % 基线、另一台电机的非整步死区及采样失效、零死区对照。
    % 各列为电机序号、控制拍数、每周期步数、设定死区(μs)、预期封锁步数、失效拍。
    cases = [1 400 400 1.0 4 inf; 2 60 200 1.1 3 40; 1 20 400 0 0 inf];
    for n = 1:size(cases,1)
        id = cases(n,1);
        count = cases(n,2);
        steps = cases(n,3);
        deadUs = cases(n,4);
        ticks = cases(n,5);
        p = InitPeDrive(id);
        p.dropAt = cases(n,6);
        in = driveCase(name,p,id);
        in = in.setBlockParameter([name '/Plant'],'BridgeMode','Switching');
        in = in.setBlockParameter([name '/Plant'],'PwmSteps',num2str(steps));
        in = in.setBlockParameter([name '/Plant'],'DeadTimeUs',num2str(deadUs));
        in = in.setModelParameter('StopTime',sprintf('%d*plant.T',count-1));
        result = sim(in);
        u = result.samples;
        y = result.control;
        shaft = result.shaft;
        pwm = result.pwm;
        phase = result.phase;
        assert(isequal(size(u),[count 11]) && isequal(size(y),[count 19]));
        assert(all(isfinite([u y shaft]),'all') && all(y(5:min(count,p.dropAt),7)==1));
        assert(isequal(pwm.time,phase.time) && size(phase.signals.values,2)==6);
        % 控制器在每个峰值读上一个物理子步的电流，步数变化不改变命中数。
        assert(isequal(u(2:end,1:6),phase.signals.values(steps:steps:end-1,:)),...
            'PE:Sample','六相电流与峰值采样时刻不符。');
        checkPwm(pwm,y,p.T,steps,ticks);
        if n==1
            assert(all(abs(y(end-19:end,9)-2)<0.05) && all(abs(y(end-19:end,10:11))<0.02,'all'));
            assert(abs(shaft(end,2)-1.2)<0.05 && shaft(end,1)>0);
        elseif isfinite(p.dropAt)
            assert(y(p.dropAt+1,16)==2 && all(y(p.dropAt+1:end,7)==0));
        end
        file = fullfile(folder,sprintf('switch%d',n));
        err = checkReplay(bin,id,file,u,y);
        save([file '.mat'],'u','y','p','shaft','pwm','phase','steps','deadUs','ticks','err');
        fprintf('switch=%d motor=%d rows=%d steps=%d blanking=%d max_error=%.9g iq=%.6g\n',...
            n,id,count,steps,ticks,err,y(end,9));
    end
end

function checkPwm(pwm,y,period,steps,ticks)
    % 独立按离散时间和控制输出重建载波、谷值装载和连续开通窗口。
    k = (0:(size(y,1)-1)*steps).';
    v = pwm.signals.values;
    assert(isequal(size(v),[numel(k) 19]) && max(abs(pwm.time-k*(period/steps)))<1e-12);
    carrier = abs(mod(k,steps)+0.5-steps/2)/(steps/2);
    assert(max(abs(v(:,1)-carrier))<1e-12,'PE:Carrier','三角载波周期或相位错误。');
    loaded = floor((k+steps/2)/steps);
    frame = [zeros(1,7); y(:,1:7)];
    duty = frame(loaded+1,1:6);
    permit = frame(loaded+1,7)==1 & y(floor(k/steps)+1,7)==1;
    assert(isequal(duty,v(:,2:7)),'PE:LoadTime','占空比未在下一谷值装载。');
    high = duty>carrier;
    requested = [high ~high] & permit;
    gates = v(:,8:19);
    assert(~any(gates(:,1:6) & gates(:,7:12),'all'),'PE:Overlap','同一桥臂上下管重叠导通。');
    % 每路门极必须连续请求 ticks+1 个样本才允许导通，撤权则立即全关。
    expected = requested;
    if ticks>0, expected = movsum(requested,[ticks 0],1)>ticks; end
    assert(isequal(gates,double(expected)) && all(any(gates,1)),...
        'PE:DeadTime','十二路门极的脉冲、死区或撤权时刻不符。');
end

function err = checkReplay(bin,id,file,u,y)
    fid = fopen([file '.txt'],'wt');
    assert(fid>=0);
    fprintf(fid,[repmat('%.17g ',1,10) '%.17g\n'],u.');
    fclose(fid);
    replay = fullfile(bin,'pe_replay.exe');
    cmd = sprintf('"%s" %d < "%s.txt" > "%s.csv"',replay,id,file,file);
    [status,log] = system(cmd);
    assert(status==0,'PE:Replay','PC replay failed %s',log);
    ref = readmatrix([file '.csv']);
    assert(isequal(size(y),size(ref)));
    err = max(abs(ref-y),[],'all');
    assert(isequal(y(:,[7 16:18]),ref(:,[7 16:18])) && err<1e-6,...
        'PE:Mismatch','Replay error %.9g',err);
end

function checkCircuit(p)
    % 单独给第二台电机施加反向等幅的两组电压，检查闭环零差模给定未覆盖的方向。
    name = 'PePlantProbe';
    in = Simulink.SimulationInput(name);
    in = in.setVariable('plant',p,'Workspace',name);
    % 零速、每套 1 V，ABC 施加负电压，UVW 施加正电压。对照理想 RL 阶跃，
    % 允许平均开关导通压降和后向欧拉离散误差。相序与两轴预期独立于电机元件。
    axes = [0;pi/6] + [0 2*pi/3 -2*pi/3];
    basis = {cos(axes),sin(axes)};
    inductance = [p.ld(1,1)-p.ld(1,2),p.lq(1,1)-p.lq(1,2)];
    for k = 1:2
        duty = 0.5 + [-1;1].*basis{k}./p.dc;
        in = in.setVariable('command',reshape(duty.',6,1),'Workspace',name);
        r = sim(in);
        current = (2/3)*sum([r.abc(end,:);r.uvw(end,:)].*basis{k},2);
        ideal = -expm1(-p.rs*p.T/inductance(k))/p.rs;
        relative = max(abs(current-[-1;1]*ideal))/ideal;
        assert(relative<0.01,'PE:Differential','差模轴 %d 的电流相对误差为 %.6g。',k,relative);
        fprintf('axis=%d current=%.8g A ideal=%.8g A relative=%.6g\n',k,current(2),ideal,relative);
    end
    % 零初值、封锁双桥时，正负载转矩应使空载转子向负方向加速。
    in = in.setBlockParameter([name '/accepted'],'Value','0');
    in = in.setBlockParameter([name '/loadNm'],'Value','0.3');
    r = sim(in);
    assert(abs(r.speed(end)+0.3*p.T/p.inertia)<1e-6,'PE:Load','轴上负载的方向或惯量不符。');
end
