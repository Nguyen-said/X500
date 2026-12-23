function checks = run_x500_sensors(showPlots, refreshTruth)
%RUN_X500_SENSORS Run IMU, GPS and barometer SLX models, plot and validate.
% run_x500_sensors              saved, self-contained 6DOF truth
% run_x500_sensors(false)       save plots without opening figures
% run_x500_sensors(true,true)   generate fresh truth from current x500_params
% All overrides use SimulationInput; saved models are not rewritten.
if nargin<1, showPlots=true; end
if nargin<2, refreshTruth=false; end
root=fileparts(mfilename('fullpath')); addpath(root);
folder=fullfile(root,'results','sensors');
if ~isfolder(folder), mkdir(folder); end
models={'X500_07_IMU','X500_08_GPS','X500_09_Barometer'};
truth=[];
if refreshTruth
    P=x500_params(); mdl='X500_06_Full_6DOF';
    in=Simulink.SimulationInput(mdl);
    in=in.setModelParameter('StopTime','10');
    fn=fieldnames(P);
    for j=1:numel(fn), in=in.setVariable(fn{j},P.(fn{j}),'Workspace',mdl); end
    in=in.setVariable('v0',[1;0.5;0],'Workspace',mdl);
    in=in.setVariable('sigma_after',P.sigma_hover*ones(4,1)+0.01+ ...
        [0.0006;-0.0006;0.0006;-0.0006],'Workspace',mdl);
    out=sim(in);
    truth=struct('truth_acceleration',out.acceleration,'truth_euler',out.euler, ...
        'truth_rates',out.rates,'truth_position',out.position,'truth_velocity',out.velocity);
    save(fullfile(folder,'truth_refreshed.mat'),'truth','P');
end
groups={{'accel','gyro','mag'},{'gps_position','gps_velocity'},{'pressure','altitude'}};
units={{'m/s^2','rad/s','uT'},{'m','m/s'},{'Pa','m'}};
rows=cell(0,4); metrics=cell(0,6);
for k=1:3
    mdl=models{k}; in=makeInput(mdl,truth); out=sim(in);
    nominal=out;
    mw=get_param(mdl,'ModelWorkspace');
    snapshot=whos(mw); parameters=struct;
    for j=1:numel(snapshot), parameters.(snapshot(j).name)=getVariable(mw,snapshot(j).name); end
    if refreshTruth
        fn=fieldnames(truth);
        for j=1:numel(fn), parameters.(fn{j})=truth.(fn{j}); end
        parameters.truth_source='Refreshed from Full_6DOF using current x500_params';
    end
    finite=true; vars=who(out);
    for j=1:numel(vars)
        x=out.get(vars{j});
        if isa(x,'timeseries'), finite=finite && all(isfinite(x.Data),'all'); end
    end
    rows(end+1,:)={mdl,'All saved signals finite',double(~finite),0}; %#ok<AGROW>
    f=figure('Name',mdl,'Color','w','Position',[80 80 1250 820], ...
        'Visible',visibility(showPlots));
    tiledlayout(numel(groups{k}),2,'TileSpacing','compact');
    for j=1:numel(groups{k})
        label=groups{k}{j}; a=out.get([label '_true']); b=out.get([label '_measured']);
        e=out.get([label '_error']);
        nexttile; hold on;
        nc=size(a.Data,2); colors=lines(nc); lg=cell(1,2*nc);
        for c=1:nc
            plot(a.Time,a.Data(:,c),'--','Color',colors(c,:),'LineWidth',1.6);
            stairs(b.Time,b.Data(:,c),'Color',colors(c,:),'LineWidth',0.7);
            lg{2*c-1}=sprintf('True %d',c); lg{2*c}=sprintf('Measured %d',c);
        end
        title(strrep(label,'_',' ')); ylabel(units{k}{j}); xlabel('Time (s)'); grid on;
        ax=gca; ax.YAxis.Exponent=0;
        legend(lg,'Location','best');
        nexttile; plot(e.Time,e.Data); grid on; xlabel('Time (s)'); ylabel(units{k}{j});
        if k==2
            title('Measurement error (truth aligned to latency)');
        else
            title('Measurement error');
        end
        ix=e.Time>0; % GPS initial output is a seeded placeholder, not a fix.
        for c=1:nc
            d=e.Data(ix,c);
            metrics(end+1,:)={mdl,label,c,mean(d),std(d),sqrt(mean(d.^2))}; %#ok<AGROW>
        end
    end
    sgtitle([strrep(mdl,'_',' ') ' | simulated sensor parameters, not hardware calibration']);
    exportgraphics(f,fullfile(folder,[mdl '_results.png']),'Resolution',150);
    savefig(f,fullfile(folder,[mdl '_results.fig']));
    if ~showPlots, close(f); end
    save(fullfile(folder,[mdl '_results.mat']),'nominal','parameters');
    % Same seeds must reproduce the same sensor samples.
    out=sim(in); delta=0;
    for j=1:numel(groups{k})
        sig=[groups{k}{j} '_measured'];
        delta=max(delta,max(abs(out.get(sig).Data-nominal.get(sig).Data),[],'all'));
    end
    rows(end+1,:)={mdl,'Fixed-seed reproducibility',delta,1e-12}; %#ok<AGROW>
    % Ideal sensors must reproduce truth (with the documented GPS delay).
    in=in.setVariable('noise_enable',0,'Workspace',mdl);
    in=in.setVariable('bias_enable',0,'Workspace',mdl); out=sim(in);
    for j=1:numel(groups{k})
        sig=[groups{k}{j} '_error'];
        rows(end+1,:)={mdl,['Ideal ' groups{k}{j}],max(abs(out.get(sig).Data),[],'all'),1e-8}; %#ok<AGROW>
    end
    if k==1
        % Compare arbitrary tilted orientation with the actual MathWorks IMU.
        in=in.setModelParameter('StopTime','1');
        euler=[0.2,-0.15,0.3]; an=[0.4,-0.2,0.1]; wn=[0.03,-0.02,0.04];
        q=quaternion(euler([3,2,1]),'euler','ZYX','frame');
        wb=rotateframe(q,wn);
        in=in.setVariable('truth_euler',constantSignal(euler),'Workspace',mdl);
        in=in.setVariable('truth_acceleration',constantSignal(an),'Workspace',mdl);
        in=in.setVariable('truth_rates',constantSignal(wb),'Workspace',mdl);
        in=in.setVariable('g_sensor',9.81,'Workspace',mdl);
        out=sim(in);
        ref=imuSensor('accel-gyro-mag','ReferenceFrame','NED', ...
            'MagneticField',parameters.B_NED');
        [ar,gr,mr]=ref(an,wn,q);
        rows(end+1,:)={mdl,'Accel vs MathWorks imuSensor',max(abs(out.accel_measured.Data(1,:)-ar)),1e-10}; %#ok<AGROW>
        rows(end+1,:)={mdl,'Gyro vs MathWorks imuSensor',max(abs(out.gyro_measured.Data(1,:)-gr)),1e-10}; %#ok<AGROW>
        rows(end+1,:)={mdl,'Mag vs MathWorks imuSensor',max(abs(out.mag_measured.Data(1,:)-mr)),1e-10}; %#ok<AGROW>
        in=in.setVariable('truth_euler',constantSignal([0,0,0]),'Workspace',mdl);
        in=in.setVariable('truth_acceleration',constantSignal([0,0,9.81]),'Workspace',mdl);
        out=sim(in);
        rows(end+1,:)={mdl,'Free fall accelerometer equals zero',max(abs(out.accel_measured.Data),[],'all'),1e-10}; %#ok<AGROW>
        in=in.setVariable('truth_acceleration',constantSignal([0,0,0]),'Workspace',mdl);
        in=in.setVariable('truth_rates',constantSignal([0,0,0]),'Workspace',mdl); out=sim(in);
        rows(end+1,:)={mdl,'Level hover accelerometer +g on z',max(abs(out.accel_measured.Data-[0,0,9.81]),[],'all'),1e-10}; %#ok<AGROW>
        in=in.setVariable('truth_rates',constantSignal([100,0,0]),'Workspace',mdl);out=sim(in);
        rows(end+1,:)={mdl,'Gyro measurement clipping',abs(out.gyro_measured.Data(1,1)-parameters.gyro_limit),1e-10}; %#ok<AGROW>
        for j=1:3
            lab=groups{k}{j}; err=nominal.get([lab '_error']).Data;
            sig=parameters.([lab '_sigma'])'; bias=parameters.([lab '_bias'])';
            rows(end+1,:)={mdl,[lab ' noise standard deviation'],max(abs(std(err)-sig)./sig),0.12}; %#ok<AGROW>
            rows(end+1,:)={mdl,[lab ' mean bias within 5 standard errors'],max(abs(mean(err)-bias)./(sig/sqrt(size(err,1)))),5}; %#ok<AGROW>
        end
    elseif k==2
        expected=out.position_current.Data(1:end-1,:);
        rows(end+1,:)={mdl,'GPS one-sample latency',max(abs(out.gps_position_measured.Data(2:end,:)-expected),[],'all'),1e-10}; %#ok<AGROW>
        dt=diff(out.gps_position_measured.Time);
        rows(end+1,:)={mdl,'GPS update period 0.2 s',max(abs(dt-parameters.Ts_gps)),1e-10}; %#ok<AGROW>
        rows(end+1,:)={mdl,'GPS validity after first update', ...
            double(out.gps_valid.Data(1) || ~all(out.gps_valid.Data(2:end))),0}; %#ok<AGROW>
        rows(end+1,:)={mdl,'GPS measurement timestamp', ...
            max(abs(out.gps_measurement_time.Data-(out.gps_measurement_time.Time-parameters.Ts_gps))),1e-10}; %#ok<AGROW>
        % ECEF/WGS84 oracle: local tangent approximation acceptable only locally.
        lla=ned2lla(out.gps_position_measured.Data,[parameters.lat_ref,parameters.lon_ref,parameters.h_reference],'ellipsoid');
        actual=out.gps_lla.Data;
        discrepancy=[(actual(:,1:2)-lla(:,1:2))*pi/180*6378137,actual(:,3)-lla(:,3)];
        rows(end+1,:)={mdl,'Local LLA vs WGS84 (m)',max(abs(discrepancy),[],'all'),0.02}; %#ok<AGROW>
    else
        rows(end+1,:)={mdl,'Pressure decreases during climb',double(out.pressure_true.Data(end)>=out.pressure_true.Data(1)),0}; %#ok<AGROW>
        in=in.setVariable('bias_enable',1,'Workspace',mdl); out=sim(in);
        rows(end+1,:)={mdl,'Pressure bias exactly 8 Pa',max(abs(out.pressure_error.Data-parameters.baro_bias)),1e-9}; %#ok<AGROW>
        rows(end+1,:)={mdl,'Positive pressure bias lowers altitude',double(any(out.altitude_error.Data>=0)),0}; %#ok<AGROW>
    end
    fprintf('%s: simulation and checks completed.\n',mdl);
end
checks=cell2table(rows,'VariableNames',{'Model','Check','Error','Tolerance'});
checks.Pass=checks.Error<=checks.Tolerance;
writetable(checks,fullfile(folder,'sensor_checks.csv'));
stats=cell2table(metrics,'VariableNames',{'Model','Signal','Axis','MeanError','StdError','RMSE'});
writetable(stats,fullfile(folder,'sensor_metrics.csv'));
disp(checks); assert(all(checks.Pass),'Sensor validation failed; see sensor_checks.csv.');
end

function in=makeInput(mdl,truth)
in=Simulink.SimulationInput(mdl);
if ~isempty(truth)
    fn=fieldnames(truth);
    for j=1:numel(fn), in=in.setVariable(fn{j},truth.(fn{j}),'Workspace',mdl); end
end
end

function ts=constantSignal(value)
ts=timeseries(repmat(value,2,1),[0;10]);
end

function s=visibility(enabled)
if enabled, s='on'; else, s='off'; end
end
