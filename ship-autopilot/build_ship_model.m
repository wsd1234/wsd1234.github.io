function mdl = build_ship_model(fis)
% BUILD_SHIP_MODEL  Programmatically build the Simulink ship-autopilot loop.
%   Plant : 1st-order Nomoto  T*dr/dt + r = K*(delta + delta_wave)
%           T = 18 s, K = 0.35 1/s  (representative small coastal vessel)
%           psi = integral(r);  all angles in degrees.
%   Rudder servo: rate limit +/-5 deg/s, position saturation +/-35 deg.
%   Wave disturbance: equivalent rudder noise (3 sinusoids, sea state ~3-4).
%   Scenario (100 s): course keeping psi_ref = 0 deg for t < 30 s,
%           then a +20 deg course change. Forward speed V = 6 m/s for track.
%   No PID branch: single fuzzy autopilot, per project requirement.

mdl = 'ShipAutopilot';
if bdIsLoaded(mdl), close_system(mdl,0); end
new_system(mdl);
set_param(mdl,'Solver','ode4','FixedStep','0.01','StopTime','100');

% ---------- base-workspace variables ----------
assignin('base','fis_ship',fis);
dt = 0.01; t = (0:dt:100)';
ref = zeros(size(t)); ref(t>=30) = 20;
assignin('base','refTS',timeseries(ref,t));
wave = 1.2*sin(0.35*t) + 0.8*sin(0.9*t+0.7) + 0.5*sin(1.7*t+2.1);
assignin('base','waveTS',timeseries(wave,t));

% ---------- helpers ----------
    function b = ab(lib,name,pos,varargin)
        b = add_block(lib,[mdl '/' name],'Position',pos,varargin{:});
    end
    function ln(src,sp,dst,dp)
        ps = get_param(src,'PortHandles');
        pd = get_param(dst,'PortHandles');
        add_line(mdl,ps.Outport(sp),pd.Inport(dp),'autorouting','on');
    end

% ---------- reference / disturbance ----------
bRef  = ab('simulink/Sources/From Workspace','RefHeading',[30 60 120 92], ...
    'VariableName','refTS','SampleTime','0');
bWave = ab('simulink/Sources/From Workspace','WaveDist',[30 320 120 352], ...
    'VariableName','waveTS','SampleTime','0');

% ---------- controller ----------
bE   = ab('simulink/Math Operations/Sum','HeadErr',[200 60 220 80],'Inputs','+-');
bMux = ab('simulink/Signal Routing/Mux','Mux',[260 60 265 140],'Inputs','2');
bFLC = ab(sprintf('fuzblock/Fuzzy Logic \nController'),'FLC',[300 70 390 120],'FIS','fis_ship');
bRate = ab('simulink/Discontinuities/Rate Limiter','RudderRate',[430 80 465 110], ...
    'RisingSlewLimit','5','FallingSlewLimit','-5');
bSat = ab('simulink/Discontinuities/Saturation','RudderSat',[500 80 535 110], ...
    'UpperLimit','35','LowerLimit','-35');
ln(bRef,1,bE,1); ln(bE,1,bMux,1); ln(bMux,1,bFLC,1);
ln(bFLC,1,bRate,1); ln(bRate,1,bSat,1);

% ---------- plant ----------
bSumD = ab('simulink/Math Operations/Sum','RudderPlusWave',[580 90 600 110],'Inputs','++');
bNom  = ab('simulink/Continuous/Transfer Fcn','Nomoto',[640 85 730 115], ...
    'Numerator','[0.35]','Denominator','[18 1]');
bPsi  = ab('simulink/Continuous/Integrator','Heading',[770 90 800 120],'InitialCondition','0');
ln(bSat,1,bSumD,1); ln(bWave,1,bSumD,2);
ln(bSumD,1,bNom,1); ln(bNom,1,bPsi,1);
ln(bPsi,1,bE,2);          % heading feedback
ln(bNom,1,bMux,2);        % yaw-rate feedback

% ---------- track kinematics (x east, y north) ----------
bDeg = ab('simulink/Math Operations/Gain','Deg2Rad',[840 90 870 120],'Gain','pi/180');
bSin = ab('simulink/Math Operations/Trigonometric Function','Sin',[900 55 930 85],'Operator','sin');
bCos = ab('simulink/Math Operations/Trigonometric Function','Cos',[900 130 930 160],'Operator','cos');
bVx  = ab('simulink/Math Operations/Gain','Vx',[960 55 990 85],'Gain','6');
bVy  = ab('simulink/Math Operations/Gain','Vy',[960 130 990 160],'Gain','6');
bX   = ab('simulink/Continuous/Integrator','PosX',[1020 55 1050 85],'InitialCondition','0');
bY   = ab('simulink/Continuous/Integrator','PosY',[1020 130 1050 160],'InitialCondition','0');
ln(bPsi,1,bDeg,1); ln(bDeg,1,bSin,1); ln(bDeg,1,bCos,1);
ln(bSin,1,bVx,1); ln(bCos,1,bVy,1); ln(bVx,1,bX,1); ln(bVy,1,bY,1);

% ---------- logging ----------
logs = {'psi',bPsi; 'r',bNom; 'e',bE; 'dcmd',bFLC; 'dact',bSat; ...
        'ref',bRef; 'wave',bWave; 'x',bX; 'y',bY};
for i = 1:size(logs,1)
    nm = logs{i,1}; src = logs{i,2};
    yy = 220 + (i-1)*45;
    bT = ab('simulink/Sinks/To Workspace',['log_' nm],[1120 yy 1190 yy+30], ...
        'VariableName',nm,'SaveFormat','Timeseries');
    ln(src,1,bT,1);
end

set_param(mdl,'SimulationCommand','update');
end
