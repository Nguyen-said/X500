function figures = plot_x500_results(selection)
%PLOT_X500_RESULTS Plot saved SLX simulation outputs; no simulation is rerun.
% plot_x500_results(5) opens the aerodynamic comparison figure.
if nargin<1, selection=1:6; end
root=fileparts(mfilename('fullpath'));
folder=fullfile(root,'results');
figures=gobjects(0);
names={'Motor and propeller','Quad-X force allocation','Position dynamics', ...
    'Attitude dynamics','Aerodynamics and gyroscopic torque','Full nonlinear 6-DOF'};
for n=selection(:)'
    file=fullfile(folder,sprintf('exercise_%02d.mat',n));
    assert(isfile(file),'Run run_all_x500(%d) first.',n);
    S=load(file,'runs','P'); r=S.runs;
    f=figure('Name',sprintf('X500 | %02d | %s',n,names{n}), ...
        'NumberTitle','off','Color','w','Position',[60 60 1400 850]);
    figures(end+1)=f; %#ok<AGROW>
    if n<=2, tiledlayout(f,2,2,'TileSpacing','compact','Padding','compact');
    else, tiledlayout(f,2,3,'TileSpacing','compact','Padding','compact'); end
    switch n
        case 1
            s=r(1).out.motor_static; d=r(1).out.motor_response;
            panel('Thrust = Ct * omega^2 | Eq (1.4)','Rotor speed (RPM)','Thrust (N)');
            plot(s.Data(:,2),s.Data(:,3),'LineWidth',2);
            panel('Reaction torque = Cm * omega^2 | Eq (1.5)','Rotor speed (RPM)','Torque (N m)');
            plot(s.Data(:,2),s.Data(:,4),'LineWidth',2);
            panel('Armed steady-state curve | Eq (1.20)','Throttle sigma','Rotor speed (RPM)');
            plot(s.Data(:,1),s.Data(:,2),'LineWidth',2);
            panel('Motor step | Eq (1.20)','Time (s)','Rotor speed (RPM)');
            lineSignal(d,2,'Simulink',1);
            target=(S.P.CR*0.6+S.P.omega_b)*30/pi;
            exact=(S.P.omega_b+S.P.CR*0.6*(1-exp(-max(d.Time-1,0)/S.P.Tm)))*30/pi;
            plot(d.Time,exact,'--','LineWidth',1.3,'DisplayName','Analytical');
            yline(target,':','Final RPM','HandleVisibility','off');
            xlim([0.98 1.08]); legend('Location','southeast');
        case 2
            titles={'Total thrust','Roll torque','Pitch torque','Yaw torque'};
            for axis=1:4
                unit='Torque (N m)'; if axis==1,unit='Thrust (N)';end
                panel([titles{axis} ' | Eq (1.18)'],'Time (s)',unit);
                for k=1:4, lineSignal(r(k).out.allocation,axis,r(k).name,1); end
                legend('Location','best','Interpreter','none');
            end
        case 3
            panel('Hover, climb and descent','Time (s)','Altitude h = -z (m)');
            for k=1:3,lineSignal(r(k).out.position,3,r(k).name,-1);end
            legend('Location','best','Interpreter','none');
            panel('Horizontal displacement with fixed tilt','Time (s)','Position (m)');
            lineSignal(r(4).out.position,1,'x: pitch +10 deg',1);
            lineSignal(r(5).out.position,2,'y: roll +10 deg',1);legend('Location','best');
            panel('Vertical velocity','Time (s)','Upward velocity -vz (m/s)');
            for k=1:3,lineSignal(r(k).out.velocity,3,r(k).name,-1);end
            legend('Location','best','Interpreter','none');
            panel('Vertical acceleration','Time (s)','Upward acceleration -az (m/s^2)');
            for k=1:3,lineSignal(r(k).out.acceleration,3,r(k).name,-1);end
            legend('Location','best','Interpreter','none');
            panel('Horizontal velocities','Time (s)','Velocity (m/s)');
            lineSignal(r(4).out.velocity,1,'vx: pitch +10 deg',1);
            lineSignal(r(5).out.velocity,2,'vy: roll +10 deg',1);legend('Location','best');
            panel('Freefall check: z = g*t^2/2','Time (s)','Downward z (m)');
            lineSignal(r(6).out.position,3,'Simulink',1);
            t=r(6).out.position.Time;plot(t,0.5*S.P.g*t.^2,'--','DisplayName','Analytical');legend('Location','best');
        case 4
            axesNames={'Roll phi','Pitch theta','Yaw psi'};
            for axis=1:3
                panel([axesNames{axis} ' | Eq (1.8)'],'Time (s)','Angle (deg)');
                lineSignal(r(axis).out.euler,axis,'Nominal inertia',180/pi);
                if axis==1,lineSignal(r(4).out.euler,1,'Double Jxx',180/pi);end
                legend('Location','best');
            end
            for axis=1:3
                panel([axesNames{axis} ' rate | Eq (1.12)'],'Time (s)','Body rate (rad/s)');
                lineSignal(r(axis).out.rates,axis,'Nominal inertia',1);
                if axis==1,lineSignal(r(4).out.rates,1,'Double Jxx',1);end
                legend('Location','best');
            end
        case 5
            panel('Prescribed wind | Eq (1.22)','Time (s)','Wind x (m/s)');
            for k=3:5,lineSignal(r(k).out.wind,1,r(k).name,1);end
            legend('Location','best','Interpreter','none');
            panel('Open-loop wind drift','Time (s)','Position x (m)');
            for k=3:5,lineSignal(r(k).out.position,1,r(k).name,1);end
            legend('Location','best','Interpreter','none');
            panel('Aerodynamic force | Eq (1.25)','Time (s)','Body drag Fx (N)');
            for k=3:5,lineSignal(r(k).out.drag_force,1,r(k).name,1);end
            legend('Location','best','Interpreter','none');
            panel('Coast from vx = 2 m/s','Time (s)','Velocity vx (m/s)');
            for k=1:2,lineSignal(r(k).out.velocity,1,r(k).name,1);end
            legend('Location','best','Interpreter','none');
            panel('Cdm sensitivity: 0.003 is illustrative','Time (s)','Roll rate p (rad/s)');
            for k=6:7,lineSignal(r(k).out.rates,1,r(k).name,1);end
            legend('Location','best','Interpreter','none');
            panel('Gyro coupling | Eq (1.6)','Time (s)','Body rates (rad/s)');
            lineSignal(r(8).out.rates,1,'p: gyro on',1);lineSignal(r(9).out.rates,1,'p: gyro off',1);
            lineSignal(r(8).out.rates,2,'q: gyro on',1);lineSignal(r(9).out.rates,2,'q: gyro off',1);
            legend('Location','best');
        case 6
            panel('Full plant: hover and collective input','Time (s)','Altitude h = -z (m)');
            for k=1:2,lineSignal(r(k).out.position,3,r(k).name,-1);end
            legend('Location','best','Interpreter','none');
            panel('Gust disturbance: open-loop drift','Time (s)','Position (m)');
            lineSignal(r(6).out.position,1,'x',1);lineSignal(r(6).out.position,2,'y',1);
            lineSignal(r(6).out.position,3,'z down',1);legend('Location','best');
            panel('Separate roll, pitch and yaw inputs','Time (s)','Angle (deg)');
            for k=3:5,lineSignal(r(k).out.euler,k-2,r(k).name,180/pi);end
            legend('Location','best','Interpreter','none');
            panel('Corresponding angular rates','Time (s)','Body rate (rad/s)');
            for k=3:5,lineSignal(r(k).out.rates,k-2,r(k).name,1);end
            legend('Location','best','Interpreter','none');
            panel('Rotor response to roll input','Time (s)','Rotor speed (RPM)');
            for k=1:4,lineSignal(r(3).out.rotors,k,sprintf('Rotor %d',k),30/pi);end
            legend('Location','best');
            panel('No controller: initial offset remains','Time (s)','Position (m)');
            for k=1:3,lineSignal(r(7).out.position,k,sprintf('Axis %d',k),1);end
            legend('Location','best');
    end
    sgtitle(sprintf('X500 | %02d - %s | Actual Simulink outputs',n,names{n}), ...
        'FontName','Arial','FontSize',17,'FontWeight','bold');
    exportgraphics(f,fullfile(folder,sprintf('exercise_%02d.png',n)),'Resolution',160);
    savefig(f,fullfile(folder,sprintf('exercise_%02d.fig',n)));
end
end

function panel(name,xlab,ylab)
nexttile; hold on; grid on; box on;
set(gca,'FontName','Arial','FontSize',10,'LineWidth',0.8);
title(name,'Interpreter','none','FontSize',11);
xlabel(xlab);ylabel(ylab);
end

function lineSignal(s,column,name,scale)
styles={'-','--',':','-.'};
index=mod(numel(findobj(gca,'Type','line')),numel(styles))+1;
plot(s.Time,scale*s.Data(:,column),'LineWidth',1.5, ...
    'LineStyle',styles{index},'DisplayName',name);
end
