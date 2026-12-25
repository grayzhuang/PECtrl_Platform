function PeDualPlant(block)
%PEDUALPLANT 两套三相绕组的双精度平均模型，分别求解耦合电感方程。
% SPDX-License-Identifier: Apache-2.0
    block.NumDialogPrms = 1;
    block.NumInputPorts = 1;
    block.NumOutputPorts = 1;
    block.SetPreCompPortInfoToDefaults();
    block.InputPort(1).Dimensions = 19;
    block.InputPort(1).DirectFeedthrough = false;
    block.OutputPort(1).Dimensions = 11;
    block.SampleTimes = [block.DialogPrm(1).Data.T 0];
    block.RegBlockMethod('PostPropagationSetup', @allocate);
    block.RegBlockMethod('InitializeConditions', @initialize);
    block.RegBlockMethod('Outputs', @measure);
    block.RegBlockMethod('Update', @advance);
end

function allocate(b)
    b.NumDworks = 1;
    b.Dwork(1).Name = 'motor';
    b.Dwork(1).Dimensions = 13;
    b.Dwork(1).DatatypeID = 0;
    b.Dwork(1).Complexity = 'Real';
    b.Dwork(1).UsedAsDiscState = true;
end

function initialize(b)
    b.Dwork(1).Data = zeros(13,1);
end

function measure(b)
    p = b.DialogPrm(1).Data;
    x = b.Dwork(1).Data;
    a = p.pairs*x(6) - p.axes;
    currents = cos(a).*x(1:2) - sin(a).*x(3:4);
    mask = 63;
    if x(7) == p.dropAt
        mask = 31;
    end
    edit = p.controlRs * double(x(7)==3);
    b.OutputPort(1).Data = [reshape(currents.',6,1); x(6); 1.2; double(x(7)>=p.enableAt); mask; edit];
end

function advance(b)
    p = b.DialogPrm(1).Data;
    x = b.Dwork(1).Data;
    y = b.InputPort(1).Data;
    % 基线当拍生效。延迟试验在半拍时切换，不额外推进控制器。
    if y(7) == 1
        if p.delayed
            x = integrate(p,x,x(8:13),p.T/2);
            x = integrate(p,x,y(1:6),p.T/2);
        else
            x = integrate(p,x,y(1:6),p.T);
        end
        x(8:13) = y(1:6);
    end
    x(7) = x(7) + 1;
    b.Dwork(1).Data = x;
end

function x = integrate(p,x,duty,dt)
        poles = p.dc.*reshape(duty,3,2).';
        voltage = poles - mean(poles,2);
        a = p.pairs*x(6) - p.axes;
        ud = (2/3)*sum(voltage.*cos(a),2);
        uq = -(2/3)*sum(voltage.*sin(a),2);
        id = x(1:2);
        iq = x(3:4);
        fluxD = p.ld*id + p.flux;
        fluxQ = p.lq*iq;
        omega = p.pairs*x(5);
        did = p.ld \ (ud - p.rs*id + omega*fluxQ);
        diq = p.lq \ (uq - p.rs*iq - omega*fluxD);
        torque = 1.5*p.pairs*sum(fluxD.*iq - fluxQ.*id);
        x(1:5) = x(1:5) + dt*[did; diq; torque/p.inertia];
        x(6) = mod(x(6) + dt*x(5), 2*pi);
end
