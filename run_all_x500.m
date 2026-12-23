function summary = run_all_x500(selection, showPlots)
%RUN_ALL_X500 Run real SLX simulations, save data, and plot six exercises.
% run_all_x500       all exercises; run_all_x500(3) position only.
% Models are self-contained. Scenario overrides do not change saved models.
if nargin < 1, selection = 1:6; end
if nargin < 2, showPlots = true; end
assert(all(ismember(selection,1:6)), 'Select exercise numbers 1 through 6.');
root = fileparts(mfilename('fullpath'));
addpath(root);
folder = fullfile(root,'results');
if ~isfolder(folder), mkdir(folder); end
models = {'X500_01_Motor_Propeller','X500_02_Control_Allocation', ...
    'X500_03_Position_Dynamics','X500_04_Attitude_Dynamics', ...
    'X500_05_Aerodynamics_Gyro','X500_06_Full_6DOF'};
P = x500_params();
rows = cell(0,9);
for exercise = selection(:)'
    cases = scenarios(exercise,P);
    runs = struct('name',{},'out',{},'overrides',{},'stopTime',{});
    for k = 1:numel(cases)
        mdl = models{exercise};
        in = Simulink.SimulationInput(mdl);
        in = in.setModelParameter('StopTime',num2str(cases(k).stop));
        names = fieldnames(P);
        for j = 1:numel(names)
            in = in.setVariable(names{j},P.(names{j}),'Workspace',mdl);
        end
        names = fieldnames(cases(k).vars);
        for j = 1:numel(names)
            in = in.setVariable(names{j},cases(k).vars.(names{j}),'Workspace',mdl);
        end
        out = sim(in);
        fprintf('[%d/6] %-24s  t = %.2f s\n',exercise,cases(k).name,out.tout(end));
        runs(k) = struct('name',cases(k).name,'out',out, ...
            'overrides',cases(k).vars,'stopTime',cases(k).stop);
        available = who(out);
        for j = 1:numel(available)
            value = out.get(available{j});
            if isa(value,'timeseries')
                assert(all(isfinite(value.Data),'all'), ...
                    'Nonfinite signal %s in %s',available{j},cases(k).name);
            end
        end
        pf = nan(1,3); vf = nan(1,3); maxAngle = NaN;
        if ismember('position',available)
            pf = out.position.Data(end,:); vf = out.velocity.Data(end,:);
        end
        if ismember('euler',available)
            maxAngle = max(abs(out.euler.Data),[],'all')*180/pi;
            assert(max(abs(out.euler.Data(:,2))) < 80*pi/180, ...
                'Scenario approaches Euler singularity.');
        end
        rows(end+1,:) = {exercise,cases(k).name,pf(1),pf(2),pf(3), ...
            vf(1),vf(2),vf(3),maxAngle}; %#ok<AGROW>
    end
    checks = validateExercise(exercise,runs,P);
    save(fullfile(folder,sprintf('exercise_%02d.mat',exercise)), ...
        'runs','checks','P','mdl','-v7.3');
    writetable(checks,fullfile(folder,sprintf('checks_%02d.csv',exercise)));
    assert(all(checks.Pass),'Physical validation failed in exercise %d.',exercise);
end
summary = cell2table(rows,'VariableNames',{'Exercise','Scenario', ...
    'x_final_m','y_final_m','z_down_final_m','vx_final_m_s', ...
    'vy_final_m_s','vz_down_final_m_s','max_abs_Euler_deg'});
if isequal(sort(unique(selection(:)')),1:6)
    writetable(summary,fullfile(folder,'summary_all.csv'));
else
    writetable(summary,fullfile(folder,'summary_selected.csv'));
end
disp(summary);
if showPlots, plot_x500_results(selection); end
fprintf('Results: %s\n',folder);
end

function C = scenarios(n,P)
C = struct('name',{},'vars',{},'stop',{});
hover = P.omega_hover*ones(4,1);
spin = hover + [20;-20;20;-20];
switch n
    case 1
        C = one('motor_step',struct('omega0',P.omega_b, ...
            'sigma_before',0,'sigma_after',0.6,'step_time',1),2);
    case 2
        patterns = [0 0 0 0;1 -1 -1 1;1 1 -1 -1;1 -1 1 -1]';
        names = {'equal_hover','roll_only','pitch_only','yaw_only'};
        for k=1:4
            C(k)=one(names{k},struct('rotor_after', ...
                sqrt(hover.^2+0.05*P.omega_hover^2*patterns(:,k))),2);
        end
    case 3
        C(1)=one('hover',struct,5);
        C(2)=one('climb',struct('thrust_after',1.1*P.m*P.g),3);
        C(3)=one('descend',struct('thrust_after',0.9*P.m*P.g),3);
        C(4)=one('pitch_10deg',struct('euler_input',[0;10;0]*pi/180, ...
            'thrust_before',P.m*P.g/cosd(10),'thrust_after',P.m*P.g/cosd(10)),3);
        C(5)=one('roll_10deg',struct('euler_input',[10;0;0]*pi/180, ...
            'thrust_before',P.m*P.g/cosd(10),'thrust_after',P.m*P.g/cosd(10)),3);
        C(6)=one('freefall_no_drag',struct('thrust_before',0,'thrust_after',0, ...
            'drag_enable',0),1);
    case 4
        C(1)=one('roll_torque',struct('tau_after',[0.002;0;0]),3);
        C(2)=one('pitch_torque',struct('tau_after',[0;0.002;0]),3);
        C(3)=one('yaw_torque',struct('tau_after',[0;0;0.002]),3);
        C(4)=one('roll_double_Jxx',struct('tau_after',[0.002;0;0],'Jxx',2*P.Jxx),3);
    case 5
        C(1)=one('coast_drag',struct('v0',[2;0;0]),5);
        C(2)=one('coast_no_drag',struct('v0',[2;0;0],'drag_enable',0),5);
        C(3)=one('constant_wind',struct('wind_const',[3;0;0]),5);
        C(4)=one('gust_wind',struct('wind_gust',[3;0;0]),5);
        C(5)=one('sine_wind',struct('wind_sine_amp',[2;0;0]),5);
        C(6)=one('rotation_no_damping',struct('rates0',[0.5;0;0]),2);
        C(7)=one('rotation_damping_demo',struct('rates0',[0.5;0;0], ...
            'Cdm',0.003*ones(3,1)),2);
        C(8)=one('gyro_on',struct('rates0',[0.25;0.15;0], ...
            'rotor_before',spin,'rotor_after',spin),2);
        C(9)=one('gyro_off',struct('rates0',[0.25;0.15;0], ...
            'rotor_before',spin,'rotor_after',spin,'gyro_enable',0),2);
    case 6
        C(1)=one('hover',struct,5);
        C(2)=one('collective_climb',struct('sigma_after', ...
            P.sigma_hover*ones(4,1)+0.025),3);
        C(3)=one('roll_input',struct('sigma_after', ...
            P.sigma_hover*ones(4,1)+0.0005*[1;-1;-1;1]),2);
        C(4)=one('pitch_input',struct('sigma_after', ...
            P.sigma_hover*ones(4,1)+0.0005*[1;1;-1;-1]),2);
        C(5)=one('yaw_input',struct('sigma_after', ...
            P.sigma_hover*ones(4,1)+0.003*[1;-1;1;-1]),2);
        C(6)=one('wind_gust_open_loop',struct('wind_gust',[3;0;0]),5);
        C(7)=one('offset_no_recovery',struct('p0',[1;-0.5;0.3]),5);
end
end

function c = one(name,vars,stop)
c=struct('name',name,'vars',vars,'stop',stop);
end

function T = validateExercise(n,r,P)
labels={}; errors=[]; limits=[];
switch n
    case 1
        x=r(1).out.motor_response;
        target=P.CR*0.6+P.omega_b;
        expected=P.omega_b+(target-P.omega_b)*(1-exp(-1));
        observed=interp1(x.Time,x.Data(:,2),1+P.Tm)*pi/30;
        labels={'Motor speed at one time constant (rad/s)','Steady speed (rad/s)'};
        errors=[abs(observed-expected);abs(x.Data(end,2)*pi/30-target)];
        limits=[0.35;1e-6]; % 0.1 ms step-edge sampling; Tm = 9.9 ms.
    case 2
        a=P.d*P.Ct/sqrt(2); delta=0.05*P.omega_hover^2;
        expected=[P.m*P.g 0 0 0;P.m*P.g 4*a*delta 0 0; ...
            P.m*P.g 0 4*a*delta 0;P.m*P.g 0 0 4*P.Cm*delta];
        for k=1:4
            labels{k}=r(k).name; %#ok<AGROW>
            errors(k,1)=max(abs(r(k).out.allocation.Data(end,:)-expected(k,:))); %#ok<AGROW>
        end
        limits=1e-10*ones(4,1);
    case 3
        labels={'Hover drift (m)','Freefall z at 1 s (m)','Freefall vz at 1 s (m)'};
        errors=[max(abs(r(1).out.position.Data),[],'all'); ...
            abs(r(6).out.position.Data(end,3)-0.5*P.g); ...
            abs(r(6).out.velocity.Data(end,3)-P.g)];
        limits=[1e-9;1e-8;1e-8];
    case 4
        labels={'Roll analytical angle (rad)','Pitch analytical angle (rad)', ...
            'Yaw analytical angle (rad)','Doubled inertia halves roll angle (rad)'};
        J=[P.Jxx P.Jyy P.Jzz];
        errors=zeros(4,1);
        for k=1:3
            errors(k)=abs(r(k).out.euler.Data(end,k)-0.5*0.002/J(k)*2^2);
        end
        errors(4)=abs(r(4).out.euler.Data(end,1)-0.5*r(1).out.euler.Data(end,1));
        limits=2e-4*ones(4,1);
    case 5
        % Positive error is forbidden energy generation in the damping terms.
        power=sum(r(1).out.drag_force.Data.*r(1).out.body_velocity.Data,2);
        expectedV=2/(1+P.Cd/P.m*2*5);
        expectedRate=0.5/(1+0.003/P.Jxx*0.5*2);
        labels={'Drag power nonpositive (W)','Coasting analytical speed (m/s)', ...
            'No-drag constant speed (m/s)','Rotational decay analytical rate (rad/s)', ...
            'Gyro does zero mechanical work (W)'};
        errors=[max([0;power]);abs(r(1).out.velocity.Data(end,1)-expectedV); ...
            abs(r(2).out.velocity.Data(end,1)-2); ...
            abs(r(7).out.rates.Data(end,1)-expectedRate); ...
            max(abs(sum(r(8).out.gyro.Data.*r(8).out.rates.Data,2)))];
        limits=1e-7*ones(5,1);
    case 6
        labels={'Hover position drift (m)','Hover rotor speed (rad/s)', ...
            'Hover torque zero (Nm)','Offset persists without controller (m)'};
        errors=[max(abs(r(1).out.position.Data),[],'all'); ...
            max(abs(r(1).out.rotors.Data-P.omega_hover),[],'all'); ...
            max(abs(r(1).out.allocation.Data(:,2:4)),[],'all'); ...
            max(abs(r(7).out.position.Data(end,:)-[1 -0.5 0.3]))];
        limits=1e-8*ones(4,1);
end
T=table(string(labels(:)),errors,limits,errors<=limits, ...
    'VariableNames',{'Check','AbsoluteError','Tolerance','Pass'});
disp(T);
end
