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
    fprintf('PeDualHarness results %s\n',folder);
    % 仅交换两路 Plant 电源，检查两个功率级和两种采样路径的桥序。
    for mode = {'Average','Switching'}
        for raw = [false true]
            for j = 1:2
                p = InitPeDrive(1,'Ideal');
                p.rawIO = raw;
                p.boardTiming = raw;
                p.count = 8;
                if raw, p.enableAt = inf; end
                p.Dc_Bus_Volt_Set = [30;48];
                if j==2, p.Dc_Bus_Volt_Set = flipud(p.Dc_Bus_Volt_Set); end
                in = driveCase(name,p,1);
                in = in.setBlockParameter([name '/Plant'],'BridgeMode',mode{1});
                in = in.setModelParameter('StopTime','(plant.count-1)*plant.T');
                out = sim(in);
                key = sprintf('bus_%s_raw%d_order%d',mode{1},raw,j);
                [err,D,E] = checkReplay(bin,1,fullfile(folder,key),out,p);
                assert(all(E.BUS_VOLTAGE_VALID_MASK==3 & E.BUS_LATCHED==0 & E.FAULTS==0));
                if raw
                    codes = 5+round(1365*p.Dc_Bus_Volt_Set.'/99.920457);
                    assert(all(double([E.ADC6 E.ADC9])==codes,'all'));
                    expected = (codes-5)*((2801-5)*(3/4095)^2/2.048)*99.920457;
                    assert(all(abs(double([D.ADC_V_DC1 D.ADC_V_DC2])-expected)<1e-5,'all'));
                end
                fprintf('%s Vdc=[%g %g] V replay=%.3g\n',key,p.Dc_Bus_Volt_Set,err);
            end
        end
    end
    checkPermitSequence(folder);
    runSpeed(name,bin,folder);
    runRaw(name,bin,folder);
    runAdcModes(name,bin,folder);
    runCases(name,bin,folder);
    checkCircuit(InitPeDrive(2,'Ideal'));
    runSwitching(name,bin,folder);
    fprintf('PeDualHarness PASS %s\n',folder);
end

function checkController(name)
    controller = [name '/Controller'];
    isr = [controller '/PWM ISR'];
    % 当前产品只有 PWM 中断。检查整机的所有变体，防止在 ISR 外另接控制模块。
    callers = find_system(name,'LookUnderMasks','all','MatchFilter',@Simulink.match.allVariants,...
        'BlockType','CCaller');
    event = [controller '/PWM event'];
    trigger = get_param(isr,'PortHandles');
    line = get_param(trigger.Trigger,'Line');
    assert(isscalar(callers) && strcmp(get_param(callers{1},'Parent'),isr) && ...
        strcmp(get_param(callers{1},'FunctionName'),'Sim_PWM_ISR') && ...
        strcmp(get_param([isr '/Interrupt'],'TriggerType'),'function-call') && ...
        line ~= -1 && get_param(line,'SrcBlockHandle') == get_param(event,'Handle') && ...
        strcmp(get_param(event,'SampleTime'),'plant.T') && ...
        isscalar(find_system(isr,'BlockType','UnitDelay')) && ...
        isempty(find_system(controller,'BlockType','S-Function')), ...
        'PE:Architecture','每个 ISR 对应一个 C Caller。当前整机只允许 PWM 事件触发唯一的控制入口。');
    ports = get_param(callers{1},'Ports');
    assert(isequal(ports(1:2),[4 5]),'PE:Ports','检查 PWM 服务端口。');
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
    % 按 A、B、A 分别冷启动，改变对象电阻，W 相采样失效，分开或同时改阻值，半拍延迟。
    ids = [1 2 1 1 1 1 1 1 1];
    for n = 1:numel(ids)
        p = InitPeDrive(ids(n),'Ideal');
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
        checkAverage(result,p);
        u = result.samples;
        y = result.control;
        shaft = result.shaft;
        assert(isequal(size(u),[400 14]) && isequal(size(y),[400 19]) && isequal(size(shaft),[400 2]));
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
        [err,D,E] = checkReplay(bin,ids(n),file,result,p);
        save([file '.mat'],'u','y','p','shaft','err','D','E');
        fprintf('case=%d motor=%d rows=%d max_error=%.9g iq=%.6g dm=%.6g fault=%d\n',...
            n,ids(n),size(y,1),err,y(end,9),max(abs(y(:,10:11)),[],'all'),y(end,16));
    end
end

function runSwitching(name,bin,folder)
    % 基线、另一台电机的非整步死区及采样失效、零死区对照。
    % 各列为电机序号、控制拍数、每周期步数、设定死区(μs)、预期封锁步数、失效拍。
    cases = [1 400 400 1.0 4 inf; 2 60 200 1.1 3 40; 1 20 400 0 0 inf; 1 60 400 1 4 inf];
    for n = 1:size(cases,1)
        id = cases(n,1);
        count = cases(n,2);
        steps = cases(n,3);
        deadUs = cases(n,4);
        ticks = cases(n,5);
        p = InitPeDrive(id,'Ideal');
        p.dropAt = cases(n,6);
        if n==4
            p.boardTiming = true;
        end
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
        assert(isequal(size(u),[count 14]) && isequal(size(y),[count 19]));
        last = min(count,p.dropAt);
        assert(all(isfinite([u y shaft]),'all') && all(y(5:last,7)==1));
        assert(isequal(pwm.time,phase.time) && size(phase.signals.values,2)==6);
        % 取峰值前一个物理子步的电流，过零中断读前半周期的锁存值。
        peaks = (1:count-1)*steps-double(p.boardTiming)*steps/2;
        assert(isequal(u(2:end,1:6),phase.signals.values(peaks,:)),...
            'PE:Sample','六相电流与峰值采样时刻不符。');
        checkPwm(pwm,y,p.T,steps,ticks,p.boardTiming,p.rawIO);
        if n==1
            assert(all(abs(y(end-19:end,9)-2)<0.05) && all(abs(y(end-19:end,10:11))<0.02,'all'));
            assert(abs(shaft(end,2)-1.2)<0.05 && shaft(end,1)>0);
        elseif isfinite(p.dropAt)
            assert(y(p.dropAt+1,16)==2 && all(y(p.dropAt+1:end,7)==0));
        end
        file = fullfile(folder,sprintf('switch%d',n));
        [err,D,E] = checkReplay(bin,id,file,result,p);
        if p.boardTiming
            assert(~any(E.FAULTS) && all(y(5:end,7)==1));
        end
        save([file '.mat'],'u','y','p','shaft','pwm','phase','steps','deadUs','ticks','err','D','E');
        fprintf('switch=%d motor=%d rows=%d steps=%d blanking=%d max_error=%.9g iq=%.6g\n',...
            n,id,count,steps,ticks,err,y(end,9));
    end
end

function checkPwm(pwm,y,period,steps,ticks,board,raw)
    % 独立按离散时间和控制输出重建载波、谷值装载和连续开通窗口。
    k = (0:(size(y,1)-1)*steps).';
    v = pwm.signals.values;
    assert(isequal(size(v),[numel(k) 19]) && max(abs(pwm.time-k*(period/steps)))<1e-12);
    carrier = abs(mod(k+double(board)*steps/2,steps)+0.5-steps/2)/(steps/2);
    assert(max(abs(v(:,1)-carrier))<1e-12,'PE:Carrier','三角载波周期或相位错误。');
    loaded = floor((k+double(~board)*steps/2)/steps);
    frame = [0.5*double(raw)*ones(1,6) 0; y(:,1:7)];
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

function checkAverage(out,p)
    % 半拍网格上独立检验两桥占空比和许可。撤权直接生效，首次开通等待整组装载。
    y = out.control;
    h = (0:2*(size(y,1)-1)).';
    delay = 2*double(p.boardTiming)+double(~p.boardTiming && p.delayed);
    source = floor((h-delay)/2)+1;
    active = source>=1 & y(max(source,1),7)>0 & y(floor(h/2)+1,7)>0;
    gates = {out.averageABC,out.averageUVW};
    for j = 1:2
        expect = zeros(numel(h),6);
        duty = y(source(active),(1:3)+3*(j-1));
        expect(active,:) = [duty 1-duty];
        assert(isequal(gates{j},expect),'PE:AverageLoad','平均桥 %d 的装载或封锁时刻不符。',j);
    end
end

function runRaw(name,bin,folder)
    % 默认开关工况及故障试验均从冷启动开始，全部经过产品校零流程。
    cases = {'default','adcMissAt','rdcTimeoutAt','rdcFaultAt','badZeroAt','exitTripAt'};
    injection = [-1 2240 2240 2240 1220 2200];
    for n = 1:numel(cases)
        p = InitPeDrive(1);
        key = cases{n};
        k = injection(n);
        if n==1
            assert(p.boardTiming && p.rawIO && p.count==2603 && p.enableAt==2202);
            in = driveCase(name,p,1);
            in = in.setBlockParameter([name '/Plant'],'BridgeMode','Switching');
            in = in.setBlockParameter([name '/Plant'],'PwmSteps','400');
            in = in.setBlockParameter([name '/Plant'],'DeadTimeUs','2');
        else
            p.(key) = k;
            p.count = k+5;
            if n==3, p.speedMode=true; p.target=12; end
            in = driveCase(name,p,1);
            in = in.setBlockParameter([name '/Plant'],'BridgeMode','Average');
        end
        in = in.setModelParameter('StopTime','(plant.count-1)*plant.T');
        out = sim(in);
        u = out.samples;
        y = out.control;
        shaft = out.shaft;
        file = fullfile(folder,['raw_' key]);
        [err,D,E] = checkReplay(bin,1,file,out,p);
        assert(height(E)==p.count && all(E.MODE(1:1200)==2) && E.MODE(1201)==3);
        assert(~any(E.SELF_TEST(1:1200)) && E.SELF_TEST(1201)==1);
        assert(~any(y(1:min(height(E),2203),7)));
        last = min(2200,height(E));
        if k>0, last = min(last,k); end
        assert(~any(E.ZERO_COUNT(1:1201)) && all(E.ZERO_COUNT(1202:last)==(1:last-1201).'));
        checkRawSensors(u,y,D,E,p);
        if n<=4
            assert(E.ZERO_COUNT(2201)==1000 && ~any(E.ZERO_READY(1:2200)) && all(E.ZERO_READY(2201:end)));
            assert(~any(E.OFFSETS_USED(1:2201)) && E.OFFSETS_USED(2202)==1 && ~any(E.ZERO_REASON));
            assert(E.MODE(2201)==3 && E.MODE(2202)==4 && E.MODE(2203)==5);
            assert(~any(E.DRIVE_ENABLE(1:2202)) && all(E.DRIVE_ENABLE(2203:end)));
            assert(~any(E.FAULTS(1:2204)) && max(abs(D{2202,{'ADC_I_A','ADC_I_B','ADC_I_C',...
                'ADC_I_U','ADC_I_V','ADC_I_W','ADC_I_DC1','ADC_I_DC2'}}))<1e-4);
        end
        if n==1
            assert(~any(E.FAULTS) && all(y(2204:end,7)==1));
            assert(~any(E.MOD_LIMIT_MASK) && all(E.PHASE_CURRENT_VALID_MASK==63 & E.IDC_VALID_MASK==3 & E.BUS_VOLTAGE_VALID_MASK==3));
            assert(any(diff(E.RDC_WORD)~=0) && all(E.POSITION_VALID==1) && ~any(E.RDC_FLAGS));
            pwm = out.pwm;
            phase = out.phase;
            steps = 400;
            peaks = (1:p.count-1)*steps-steps/2;
            assert(isequal(u(2:end,1:6),phase.signals.values(peaks,:)));
            checkPwm(pwm,y,p.T,steps,8,true,true);
            assert(shaft(end,1)>0 && abs(mean(y(end-99:end,9))-2)<0.05 && ...
                abs(mean(shaft(end-99:end,2))-1.2)<0.05,'PE:RawTrack','检查量化闭环尾段平均值。');
            fprintf('Raw PWM last 100 events: iq mean=%.6g range=[%.6g %.6g] A, torque mean=%.6g Nm, max DM=%.6g A\n',...
                mean(y(end-99:end,9)),min(y(end-99:end,9)),max(y(end-99:end,9)),...
                mean(shaft(end-99:end,2)),max(abs(y(end-99:end,10:11)),[],'all'));
            writetable([E D],[file '.csv']);
            save([file '.mat'],'p','u','y','D','E','err','shaft','pwm','phase','steps','-v7.3');
            clear pwm phase
        else
            row = k+1;
            checkAverage(out,p);
            assert(~any(E.FAULTS(1:k)) && all(E.FAULTS(row:end)~=0) && ~any(y(row:end,7)));
            if n<=4, assert(y(k,7)==1); end
            switch key
                case 'adcMissAt'
                    assert(~E.ADC_READY(row) && E.ADC_MISSES(row)==1 && bitget(E.FAULTS(row),14));
                case 'rdcTimeoutAt'
                    assert(E.RDC_STATUS(row)==2 && E.RDC_FLAGS(row)==512 && ~E.POSITION_VALID(row));
                    assert(bitget(E.FAULTS(row),9) && isequal(double(E.EVENT(E.SPEED_CALLED==1)),[2209;2219;2229;2239]));
                case 'rdcFaultAt'
                    assert(E.RDC_FAULT(row)==64 && E.RDC_FLAGS(row)==64 && bitget(E.FAULTS(row),9));
                case 'badZeroAt'
                    assert(bitget(E.ZERO_REASON(row),3) && E.ZERO_BAD_CH_MASK(row)==1 && ~any(E.ZERO_READY));
                    assert(E.ZERO_COUNT(row)==19 && bitget(E.FAULTS(row),13));
                case 'exitTripAt'
                    assert(E.ZERO_COUNT(row)==1000 && bitget(E.ZERO_REASON(row),6) && ~any(E.ZERO_READY));
                    assert(E.EXIT_TRIP_PHASE_MASK(row)==1 && bitget(E.FAULTS(row),1));
            end
            save([file '.mat'],'p','u','y','D','E','shaft','err');
        end
        fprintf('raw=%s rows=%d zero=%d faults=%d max_error=%.9g\n',...
            key,height(E),E.ZERO_COUNT(end),E.FAULTS(end),err);
        clear out
    end
end

function runAdcModes(name,bin,folder)
    % 默认试验已覆盖全自动。其余三种组合独立冷启动并核对单个 C Caller 的观测。
    dest = fullfile(folder,'adc');
    mkdir(dest);
    for mask = 1:3
        p = InitPeDrive(1);
        p.adcCal = [bitget(mask,1) bitget(mask,2) 4 0.999];
        p.count = 2208;
        in = driveCase(name,p,1);
        in = in.setBlockParameter([name '/Plant'],'BridgeMode','Average');
        in = in.setModelParameter('StopTime','(plant.count-1)*plant.T');
        out = sim(in);
        file = fullfile(dest,sprintf('mode%d',mask));
        [err,D,E] = checkReplay(bin,1,file,out,p);
        assert(all(E.ADC_VERSION==2 & E.ADC_MANUAL==mask) && ~any(E.FAULTS));
        assert(E.ZERO_READY(2201) && ~E.OFFSETS_USED(2201) && E.OFFSETS_USED(2202));
        assert(all(out.control(2204:end,7)==1) && ~any(E.ADC_FIRST));
        a = double(E{:,cellstr(compose('ADC%d',0:11))});
        zero = a(:,11);
        gain = (a(:,12)-a(:,11))*(3/4095)/2.048;
        if p.adcCal(1), zero(:) = p.adcCal(3); end
        if p.adcCal(2), gain(:) = p.adcCal(4); end
        assert(all(double(D.ADC_ZERO_CODE)==zero) && max(abs(double(D.ADC_GAIN)-gain))<2e-7);
        assert(max(abs(double(D.ADC_SCALE)-gain*(3/4095)))<3e-10);
        volts = (a(:,[2 1 5 3 4 6 8 9 7 10])-zero).*(gain*(3/4095));
        assert(max(abs(double(D{:,{'ADC_V_A','ADC_V_B','ADC_V_C','ADC_V_U','ADC_V_V',...
            'ADC_V_W','ADC_V_IDC1','ADC_V_IDC2','ADC_V_BUS1','ADC_V_BUS2'}})-volts),[],'all')<1e-6);
        save([file '.mat'],'D','E','p','err');
        fprintf('adc mode=%d rows=%d max_error=%g\n',mask,height(E),err);
    end
end

function checkRawSensors(u,y,D,E,p)
    % 从物理输入单独重建 ADC 引脚顺序、地和参考校正以及前一拍提交的偏置。
    a = double(E{:,cellstr(compose('ADC%d',0:11))});
    good = E.ADC_READY==1;
    assert(all(E.ADC_VERSION==1) && ~any(E.ADC_MANUAL));
    assert(all(E.ADC_RECEIVED(good)==255) && all(E.ADC_REASON(good)==0));
    assert(all(E.ADC_REASON(~good)==1 & E.ADC_RECEIVED(~good)==0 & D.ADC_SCALE(~good)==0));
    assert(all(a(good,11)==5 & a(good,12)==2801));
    phase = [2 1 5 3 4 6];
    mid = [1.654 1.647 1.656 1.645 1.657 1.644];
    codes = 5+round(1365*(mid+u(:,1:6)/24.99));
    if p.badZeroAt>=0, codes(p.badZeroAt+1,1)=5+round(1365*1.72); end
    assert(isequal(a(good,phase),codes(good,:)) && all(a(good,[7 10])==5+round(1365*p.Dc_Bus_Volt_Set.'/99.920457),'all'));
    gain = (a(:,12)-a(:,11))*(3/4095)^2/2.048;
    volts = (a-a(:,11)).*gain;
    assert(all(abs(double(D.ADC_SCALE(good))-gain(good))<3e-10));
    assert(all(double(D.ADC_ZERO_CODE(good))==a(good,11)));
    offset = double(D{:,{'OFFSET_A','OFFSET_B','OFFSET_C','OFFSET_U','OFFSET_V','OFFSET_W','OFFSET_DC1','OFFSET_DC2'}});
    assert(all(offset(E.ZERO_READY==0,:)==double(single(1.65)),'all'));
    if any(E.ZERO_READY)
        expected = mean(volts(1202:2201,[phase 8 9]),1);
        assert(max(abs(offset(2201:end,:)-expected),[],'all')<1e-6 && numel(unique(expected))==8);
    end
    previous = [repmat(1.65,1,8);offset(1:end-1,:)];
    amps = double(D{:,{'ADC_I_A','ADC_I_B','ADC_I_C','ADC_I_U','ADC_I_V','ADC_I_W','ADC_I_DC1','ADC_I_DC2'}});
    assert(max(abs(amps(good,:)-(volts(good,[phase 8 9])-previous(good,:))*24.99),[],'all')<2e-5);
    assert(max(abs(double(D{good,{'ADC_V_DC1','ADC_V_DC2'}})-volts(good,[7 10])*99.920457),[],'all')<1e-5);
    code = mod(round(u(:,7)*4096/(2*pi)),4096);
    ok = E.POSITION_VALID==1;
    assert(isequal(double(E.RDC_WORD(ok)),mod(code(ok)+4025,4096)*16));
    assert(max(abs(double(D.THETA_MECH(ok))-code(ok)*(2*pi/4096)))<1e-6);
    compare = double(E{:,{'CMP_A','CMP_B','CMP_C','CMP_U','CMP_V','CMP_W'}});
    assert(isequal(compare/7500,y(:,1:6)));
end

function runSpeed(name,bin,folder)
    p = InitPeDrive(1,'Ideal');
    p.speedMode = true;
    p.target = 50;
    p.exitTripAt = 31;
    in = driveCase(name,p,1);
    in = in.setBlockParameter([name '/Plant'],'BridgeMode','Average');
    in = in.setModelParameter('StopTime','39*plant.T');
    out = sim(in);
    checkAverage(out,p);
    file = fullfile(folder,'speed');
    [err,D,E] = checkReplay(bin,1,file,out,p);
    u = out.samples;
    y = out.control;
    shaft = out.shaft;
    assert(height(E)==40 && all(E.SPEED_MODE==1));
    called = find(E.SPEED_CALLED);
    assert(isequal(double(E.EVENT(called)),[9;19;29]) && isequal(E.SPEED_UPDATED,E.SPEED_CALLED));
    assert(isequal(D.SPEED_FBK(called),D.SPEED_NOW(called-1)) && D.SPEED_FBK(20)~=D.SPEED_NOW(20));
    % 默认速率每个速度拍最多改变 10 r/min，首拍直接取上次已提交的反馈。
    first = double(D.SPEED_NOW(9));
    assert(abs(double(D.SPEED_RAMP(10))-(first+max(-10,min(10,p.target-first)))) < 1e-5);
    assert(~any(E.SPEED_CTRL_VALID(1:9)) && ~any(E.CUR_CMD_VALID(1:9)) && ~any(y(1:9,7)));
    rows = 10:32;
    origins = 10*floor((double(E.EVENT(rows))+1)/10)-1;
    assert(all(E.CUR_CMD_VALID(rows)) && isequal(double(E.TORQUE_ORIGIN(rows)),origins));
    assert(all(E.SPEED_CTRL_VALID(10:31)) && ~any(E.SPEED_CTRL_VALID(32:end)));
    assert(all(D.SPEED_INTEGRAL(32:end)==0 & D.SPEED_RAMP(32:end)==0 & D.TORQUE_HOLD(32:end)==0));
    assert(isequal(D.TORQUE_READ(rows),D.TORQUE_HOLD(origins+1)) && D.TORQUE_READ(20)~=D.TORQUE_READ(19));
    checkExit(E,y,32);
    save([file '.mat'],'u','y','shaft','p','D','E','err');
    writetable([E D],[file '.csv']);
    fprintf('speed rows=%d torque[9,19,20]=%.7g %.7g %.7g source[20]=%d exit_trip=%d max_error=%.9g\n',...
        height(E),D.TORQUE_READ([10 20 21]),E.TORQUE_ORIGIN(21),E.EVENT(32),err);
end

function checkExit(E,y,i)
    % 控制已生成请求，出口跳闸当拍立即撤销普通 PWM 许可。
    assert(y(i-1,7)==1 && E.PWM_REQ_VALID(i)==1 && E.EXIT_TRIP_PHASE_MASK(i)==1);
    assert(all(E.FAULTS(i:end)==1) && ~any(y(i:end,7)) && ~any(E.PWM_REQ_VALID(i+1:end)));
end

function [err,D,E] = checkReplay(bin,id,file,out,p)
    u = out.samples;
    y = out.control;
    [D,E] = PeDriveDiag(out);
    k = (0:size(y,1)-1).';
    assert(isequal(double(E.EVENT),k) && all(E.INSTANCE==1) && all(E.RAW_IO==p.rawIO));
    if p.rawIO
        assert(isequal(double(E.SAMPLE),double(E.ADC_READY).*cumsum(E.ADC_READY>0)));
    else
        assert(isequal(E.EVENT,E.SAMPLE));
    end
    assert(isequal(double(E.ASW_CALLS),k+1) && isequal(double(E.SPEED_DUE),double(mod(k,10)==9)));
    assert(size(u,2)==14 && all(u(:,14)==3) && ...
        all(abs(u(:,12:13)-p.Dc_Bus_Volt_Set.')<1e-9,'all'));
    if ~p.rawIO
        assert(isequal([D.ADC_V_DC1 D.ADC_V_DC2],single(u(:,12:13))));
    end
    assert(width(D)==77 && width(E)==80 && size(y,2)==19 && all(E.LOAD_ID==E.EVENT+1));
    assert(all(y(:,7)==0 | y(:,7)==1) && all(~y(:,7) | (E.PWM_REQ_VALID==1 & ~E.FAULTS)));
    assert(isequal(double([E.FAULTS E.VERSION E.MODE]),y(:,16:18)));
    assert(all(E.CUR_CMD_EVENT(E.CUR_CMD_VALID==1)==E.EVENT(E.CUR_CMD_VALID==1)));
    if ~p.speedMode
        assert(~any(E.SPEED_CALLED | E.SPEED_UPDATED | E.SPEED_CTRL_VALID));
        assert(all(D.TORQUE_READ(E.CUR_CMD_VALID==1)==single(p.target)));
    end
    % 按控制器真实的读点和提交点检查，不用本拍命令代替上一拍的状态。
    state = D{:,{'INT_STATE_MD','INT_STATE_MQ','INT_STATE_DD','INT_STATE_DQ'}};
    old = D{:,{'INT_OLD_MD','INT_OLD_MQ','INT_OLD_DD','INT_OLD_DQ'}};
    candidate = D{:,{'INT_CAND_MD','INT_CAND_MQ','INT_CAND_DD','INT_CAND_DQ'}};
    committed = E.CUR_INT_COMMIT==1;
    held = E.MOD_LIMIT_MASK~=0 & E.PWM_REQ_VALID==1;
    % 出口跳闸保留计算和请求证据，拍末正式状态已供下一拍从零开始。
    trip = E.EXIT_TRIP_PHASE_MASK~=0;
    assert(~any(committed & held) && all(state(trip,:)==0,'all'));
    assert(isequal(state(held & ~trip,:),old(held & ~trip,:)));
    assert(isequal(committed(trip),E.PWM_REQ_VALID(trip)==1 & E.MOD_LIMIT_MASK(trip)==0));
    assert(all(isfinite(D{:,:}),'all') && isequal(double(state),y(:,12:15)));
    assert(all(old(1,:)==0) && isequal(old(2:end,:),state(1:end-1,:)));
    assert((any(committed) || (p.rawIO && ~any(E.CUR_LOOP_CALLED) && ~any(y(:,7)))) && ...
        isequal(state(committed & ~trip,:),candidate(committed & ~trip,:)));
    assert(isequal(double(D{:,{'I_FBK_MD','I_FBK_MQ','I_FBK_DD','I_FBK_DQ'}}),y(:,8:11)));
    period = round(p.T*1e6);
    now = (k+double(p.rawIO))*period;
    offset = double(p.boardTiming)*period/2;
    assert(isequal(double(E.SAMPLE_US),mod(now-offset,2^32)) && isequal(double(E.POSITION_US),now));
    assert(isequal(double(E.LOAD_US),now+period/2+offset) && isequal(double(E.CENTER_US),now+period+offset));
    fid = fopen([file '.txt'],'wt');
    assert(fid>=0);
    fprintf(fid,[repmat('%.17g ',1,size(u,2)-1) '%.17g\n'],u.');
    fclose(fid);
    replay = fullfile(bin,'pe_replay.exe');
    if p.rawIO
        cmd = sprintf('"%s" %d --raw %d %d %d %d %d %d %d %d %d %.17g %.17g < "%s.txt" > "%s.isr.csv"',...
            replay,id,p.speedMode,p.boardTiming,p.exitTripAt,...
            p.adcMissAt,p.rdcTimeoutAt,p.rdcFaultAt,p.badZeroAt,p.adcCal,file,file);
    else
        cmd = sprintf('"%s" %d --isr %d %d %d < "%s.txt" > "%s.isr.csv"',...
            replay,id,p.speedMode,p.boardTiming,p.exitTripAt,file,file);
    end
    [status,log] = system(cmd);
    assert(status==0,'PE:Replay','ISR replay failed %s',log);
    ref = readmatrix([file '.isr.csv']);
    actual = [y double(D{:,:}) double(E{:,:})];
    [delta,mismatch] = PeDriveReplayDiff(actual,ref,width(E),true);
    err = max(delta(:,1:size(y,2)+width(D)),[],'all');
    first = find(any(mismatch,2),1);
    if ~isempty(first)
        keys = [cellstr(compose('control_%d',1:size(y,2))) D.Properties.VariableNames E.Properties.VariableNames];
        col = find(mismatch(first,:),1);
        error('PE:Trace','事件 %d 的 %s 首次失配，Simulink %.17g，PC %.17g。',...
            first-1,keys{col},actual(first,col),ref(first,col));
    end
    % 原有转矩工况另走独立的直接 RTE 回放，防止共用服务掩盖适配错误。
    if p.speedMode || p.boardTiming || p.exitTripAt>=0, return; end
    cmd = sprintf('"%s" %d < "%s.txt" > "%s.csv"',replay,id,file,file);
    [status,log] = system(cmd);
    assert(status==0,'PE:Replay','PC replay failed %s',log);
    ref = readmatrix([file '.csv']);
    [delta,mismatch] = PeDriveReplayDiff(y,ref,0,true);
    err = max(err,max(delta,[],'all'));
    assert(~any(mismatch,'all'),'PE:Mismatch','Replay error %.9g',err);
end

function checkPermitSequence(folder)
    % 在临时探针副本上施加七拍独立命令，不改调用者已打开的模型。
    [~,name] = fileparts(tempname(folder));
    file = fullfile(folder,[name '.slx']);
    copyfile(get_param('PePlantProbe','FileName'),file);
    load_system(file);
    guard = onCleanup(@() close_system(name,0)); %#ok<NASGU>
    p = InitPeDrive(1,'Ideal');
    p.boardTiming = true;
    d = [0.2 0.3 0.4 0.6 0.7 0.8];
    y = [d; d; fliplr(d); fliplr(d); fliplr(d); d; fliplr(d)];
    y(:,7) = [0;1;1;1;0;1;1];
    t = (0:6)'*p.T;
    load_system('simulink');
    in = Simulink.SimulationInput(name);
    in = in.setVariable('plant',p,'Workspace',name);
    for j = 1:2
        key = {'duty','PwmPermit'};
        block = [name '/' key{j}];
        pos = get_param(block,'Position');
        delete_line(name,[key{j} '/1'],sprintf('Plant/%d',j));
        delete_block(block);
        variable = ['seq' key{j}];
        add_block('simulink/Sources/From Workspace',block,'Position',pos,...
            'VariableName',variable,'SampleTime','plant.T','Interpolate','off',...
            'OutputAfterFinalValue','Holding final value');
        add_line(name,[key{j} '/1'],sprintf('Plant/%d',j));
        if j==1, seq = y(:,1:6); else, seq = y(:,7); end
        in = in.setVariable(variable,[t seq],'Workspace',name);
    end
    % 末值保持到第七个区间结束，覆盖恢复后的死区和十二路首次重新导通。
    in = in.setModelParameter('FixedStep','auto','StopTime','7*plant.T');
    held = [y; y(end,:)];
    plant = [name '/Plant'];
    avg = sim(in.setBlockParameter(plant,'BridgeMode','Average'));
    checkAverage(struct('control',held,'averageABC',avg.averageABC,'averageUVW',avg.averageUVW),p);
    in = in.setBlockParameter(plant,'BridgeMode','Switching');
    in = in.setBlockParameter(plant,'PwmSteps','400');
    in = in.setBlockParameter(plant,'DeadTimeUs','1');
    sw = sim(in);
    checkPwm(sw.pwm,held,p.T,400,4,true,false);
    gates = sw.pwm.signals.values(6*400+(1:400),8:19);
    assert(~any(gates(1:4,:),'all') && all(any(gates,1)),...
        'PE:Reopen','恢复后须先完成死区，再按已装载的指令建立十二路脉冲。');
    fprintf('PwmPermit PASS 7 frames, Average and Switching, 12 gates\n');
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
        duty = 0.5 + [-1;1].*basis{k}./p.Dc_Bus_Volt_Set;
        in = in.setVariable('dutyCmd',reshape(duty.',6,1),'Workspace',name);
        r = sim(in);
        current = (2/3)*sum([r.abc(end,:);r.uvw(end,:)].*basis{k},2);
        ideal = -expm1(-p.rs*p.T/inductance(k))/p.rs;
        relative = max(abs(current-[-1;1]*ideal))/ideal;
        assert(relative<0.01,'PE:Differential','差模轴 %d 的电流相对误差为 %.6g。',k,relative);
        fprintf('axis=%d current=%.8g A ideal=%.8g A relative=%.6g\n',k,current(2),ideal,relative);
    end
    % 零初值、封锁双桥时，正负载转矩应使空载转子向负方向加速。
    in = in.setBlockParameter([name '/PwmPermit'],'Value','0');
    in = in.setBlockParameter([name '/loadNm'],'Value','0.3');
    r = sim(in);
    assert(abs(r.speed(end)+0.3*p.T/p.inertia)<1e-6,'PE:Load','轴上负载的方向或惯量不符。');
end
