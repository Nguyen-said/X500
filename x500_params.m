function P = x500_params()
%X500_PARAMS X500 estimates in SI; model workspaces contain a saved copy.
% Source: earlier x500/x500_parameters.m. Not experimentally validated.
P.m = 2; P.g = 9.8;
P.Jxx = 0.01973; P.Jyy = 0.01973; P.Jzz = 0.03404;
P.d = 0.25; P.Ct = 1.201e-5; P.Cm = 1.606e-7;
P.CR = 772.75; P.omega_b = 201.26; P.Tm = 0.0099;
P.Jm = 7.86e-5; P.Cd = 0.08122;
P.Cdm = [0;0;0]; % Unknown: zero baseline, NOT an identified estimate.
P.drag_enable = 1; P.gyro_enable = 1;
P.omega_hover = sqrt(P.m*P.g/(4*P.Ct));
P.sigma_hover = (P.omega_hover-P.omega_b)/P.CR;
P.omega0 = P.omega_hover*ones(4,1);
P.v0 = zeros(3,1); P.p0 = zeros(3,1);
P.rates0 = zeros(3,1); P.euler0 = zeros(3,1);
P.sigma_before = P.sigma_hover*ones(4,1);
P.sigma_after = P.sigma_before;
P.rotor_before = P.omega0; P.rotor_after = P.omega0;
P.thrust_before = P.m*P.g; P.thrust_after = P.m*P.g;
P.euler_input = zeros(3,1);
P.tau_before = zeros(3,1); P.tau_after = [0.002;0;0];
P.wind_const = zeros(3,1); P.wind_gust = zeros(3,1);
P.wind_sine_amp = zeros(3,1);
P.step_time = 1;
end
