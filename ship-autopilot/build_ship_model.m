% BUILD_SHIP_MODEL  Build & save the Simulink model of the fuzzy ship autopilot.
%   Closed loop: e = psi_ref - psi ; [e;r] -> FLC -> rate/position limits
%   -> + wave disturbance -> Nomoto ship (K=0.35, T=18) -> r -> psi.
%   Track: x' = V sin(psi), y' = V cos(psi), V = 6 m/s.
%   Run once, then use open_ship.m / run_ship_sim.m.

mdl = 'ShipAutopilot';
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl); load_system(mdl);

K = 0.35; T = 18; V = 6;                 % Nomoto gain [1/s], time const [s], speed [m/s]
set_param(mdl, 'Solver','ode4', 'FixedStep','0.01', 'StopTime','100');

add_block('simulink/Sources/From Workspace', [mdl '/RefHeading'], ...
    'VariableName','refTS', 'Position',[30 60 120 90]);
add_block('simulink/Sources/From Workspace', [mdl '/WaveDist'], ...
    'VariableName','waveTS', 'Position',[30 250 120 280]);
add_block('simulink/Math Operations/Sum', [mdl '/HeadErr'], ...
    'Inputs','+-', 'Position',[170 65 200 95]);
add_block('simulink/Signal Routing/Mux', [mdl '/Mux'], ...
    'Inputs','2', 'Position',[250 120 255 180]);
add_block('fuzzylogiccontrollerlib/Fuzzy Logic Controller', [mdl '/FLC'], ...
    'FIS','fis_ship', 'Position',[300 120 380 180]);
add_block('simulink/Discontinuities/Rate Limiter', [mdl '/RudderRate'], ...
    'RisingSlewLimit','5', 'FallingSlewLimit','-5', 'Position',[420 130 460 170]);
add_block('simulink/Discontinuities/Saturation', [mdl '/RudderSat'], ...
    'UpperLimit','35', 'LowerLimit','-35', 'Position',[500 130 540 170]);
add_block('simulink/Math Operations/Sum', [mdl '/RudderPlusWave'], ...
    'Inputs','++', 'Position',[580 140 610 170]);
add_block('simulink/Continuous/Transfer Fcn', [mdl '/Nomoto'], ...
    'Numerator','[0.35]', 'Denominator','[18 1]', 'Position',[650 130 730 170]);
add_block('simulink/Continuous/Integrator', [mdl '/Heading'], ...
    'Position',[780 130 810 170]);

% --- track over ground ---
add_block('simulink/Math Operations/Gain', [mdl '/Deg2Rad'], ...
    'Gain','pi/180', 'Position',[850 220 890 250]);
add_block('simulink/Math Operations/Trigonometric Function', [mdl '/Sin'], ...
    'Operator','sin', 'Position',[930 200 960 230]);
add_block('simulink/Math Operations/Trigonometric Function', [mdl '/Cos'], ...
    'Operator','cos', 'Position',[930 260 960 290]);
add_block('simulink/Math Operations/Gain', [mdl '/Vx'], 'Gain','6', 'Position',[1000 200 1030 230]);
add_block('simulink/Math Operations/Gain', [mdl '/Vy'], 'Gain','6', 'Position',[1000 260 1030 290]);
add_block('simulink/Continuous/Integrator', [mdl '/PosX'], 'Position',[1070 200 1100 230]);
add_block('simulink/Continuous/Integrator', [mdl '/PosY'], 'Position',[1070 260 1100 290]);

% --- logging ---
logs = {'psi','r','e','dcmd','dact','ref','wave','x','y'};
srcs = {'Heading/1','Nomoto/1','HeadErr/1','FLC/1','RudderSat/1','RefHeading/1','WaveDist/1','PosX/1','PosY/1'};
for i = 1:numel(logs)
    add_block('simulink/Sinks/To Workspace', [mdl '/log_' logs{i}], ...
        'VariableName', logs{i}, 'SaveFormat','Timeseries', ...
        'Position',[1180 40+45*i 1260 70+45*i]);
end

% --- wiring ---
L = { 'RefHeading/1','HeadErr/1'; 'Heading/1','HeadErr/2'; ...
      'HeadErr/1','Mux/1'; 'Nomoto/1','Mux/2'; 'Mux/1','FLC/1'; ...
      'FLC/1','RudderRate/1'; 'RudderRate/1','RudderSat/1'; ...
      'RudderSat/1','RudderPlusWave/1'; 'WaveDist/1','RudderPlusWave/2'; ...
      'RudderPlusWave/1','Nomoto/1'; 'Nomoto/1','Heading/1'; ...
      'Heading/1','Deg2Rad/1'; 'Deg2Rad/1','Sin/1'; 'Deg2Rad/1','Cos/1'; ...
      'Sin/1','Vx/1'; 'Cos/1','Vy/1'; 'Vx/1','PosX/1'; 'Vy/1','PosY/1' };
for i = 1:size(L,1)
    add_line(mdl, L{i,1}, L{i,2}, 'autorouting','on');
end
for i = 1:numel(logs)
    add_line(mdl, srcs{i}, ['log_' logs{i} '/1'], 'autorouting','on');
end

save_system(mdl, fullfile(pwd, [mdl '.slx']));
fprintf('Model saved: %s.slx\n', mdl);
