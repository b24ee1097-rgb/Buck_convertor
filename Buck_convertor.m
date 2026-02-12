clc;
clear;
close all;

%% PARAMETERS
L = 2.2e-3;        % Inductor (H)
R_L = 0.033;       % Inductor ESR (Ohm)
Vdc = 100;         % DC bus voltage (V)

Rload1 = 5;        % Initial load resistance (Ohm)
Rload2 = 2;        % Changed load resistance (Ohm)
R_change_time = 0.05; % Time at which load changes (s)

Ts = 1e-4;         % Sampling time (s)
Tsim = 0.1;        % Total simulation time (s)

Iref = 5;          % Reference current (A)

%% PI CONTROLLER (Magnitude Optimum Approximation)
Tdelay = Ts;       % Total delay ≈ 1 sampling period
Kp = L / (2*Tdelay);
Ki = (R_L) / (2*Tdelay);

%% INITIALIZATION
N = round(Tsim/Ts);
i = zeros(1,N);
vPI = 0;
integral = 0;
time = (0:N-1)*Ts;

Rload = Rload1;

%% SIMULATION LOOP
for k = 1:N-1
    
    % Change load resistance
    if time(k) > R_change_time
        Rload = Rload2;
    end
    
    % Load voltage
    vload = Rload * i(k);
    
    % PI Controller
    error = Iref - i(k);
    integral = integral + error*Ts;
    vPI = Kp*error + Ki*integral;
    
    % Voltage reference with feedforward
    vconv_ref = vload + vPI;
    
    % Duty cycle computation
    d = vconv_ref / Vdc;
    
    % Saturation
    d = max(0,min(1,d));
    
    % Converter voltage
    vconv = d * Vdc;
    
    % Inductor differential equation
    di_dt = (vconv - (R_L + Rload)*i(k))/L;
    
    % Euler integration
    i(k+1) = i(k) + Ts*di_dt;
end
%% PLOTS
figure;
plot(time,i,'LineWidth',2)
hold on

% Replacement for yline(Iref,'r--','LineWidth',2)
plot(xlim, [Iref Iref], 'r--', 'LineWidth', 2)

xlabel('Time (s)')
ylabel('Inductor Current (A)')
title('Buck Converter Current Control with Load Change')
legend('Inductor Current','Reference')
grid on

print -dpng output.png

