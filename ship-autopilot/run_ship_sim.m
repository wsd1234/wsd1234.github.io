% RUN_SHIP_SIM  Run the fuzzy ship autopilot simulation and export results.
%   Scenario: 0-30 s course keeping at 0 deg in waves; 30-100 s change to 20 deg.
%   Outputs: ship_results.mat, metrics.json, figures (heading/rudder/track/mf/surface/aggregation/model).

here = fileparts(mfilename('fullpath'));
cd(here);

% ---------- FIS ----------
if exist('fis_ship.fis','file')
    fis = readfis('fis_ship.fis');
else
    build_fis_ship; writeFIS(fis, 'fis_ship');
end
assignin('base','fis_ship',fis);

% ---------- scenario & disturbance ----------
Tend = 100; t = (0:0.01:Tend)';
ref = 20*(t>=30);                                   % heading command [deg]
wave = 1.2*sin(0.35*t) + 0.8*sin(0.9*t+0.7) + 0.5*sin(1.7*t+2.1);  % equiv. rudder disturbance [deg]
refTS  = timeseries(ref, t);
waveTS = timeseries(wave, t);
assignin('base','refTS',refTS); assignin('base','waveTS',waveTS);

% ---------- model ----------
if ~exist('ShipAutopilot.slx','file'), build_ship_model; end
load_system('ShipAutopilot');
simOut = sim('ShipAutopilot', 'StopTime','100');

g = @(n) simOut.get(n).Values.Data;
tt = simOut.get('psi').Values.Time;
psi = g('psi'); r = g('r'); e = g('e'); dcmd = g('dcmd'); dact = g('dact');
rf = g('ref'); wv = g('wave'); x = g('x'); y = g('y');

% ---------- four-stage worked example (e=-8 deg, r=-0.6 deg/s) ----------
ex_e = -8; ex_r = -0.6;
mf1 = fis.Inputs(1).MembershipFunctions; mf2 = fis.Inputs(2).MembershipFunctions;
mu_e = arrayfun(@(m) evalmf(m, ex_e), mf1);
mu_r = arrayfun(@(m) evalmf(m, ex_r), mf2);
rl = fis.Rules;
w = zeros(numel(rl),1); cons = zeros(numel(rl),1);
for k = 1:numel(rl)
    w(k) = min(mu_e(rl(k).Antecedent(1)), mu_r(rl(k).Antecedent(2)));
    cons(k) = rl(k).Consequent(1);
end
xg = (-35:0.2:35)'; mfo = fis.Outputs(1).MembershipFunctions;
mu_o = zeros(numel(mfo), numel(xg));
for k = 1:numel(mfo), mu_o(k,:) = evalmf(mfo(k), xg); end
act = w > 0;
clipped = min(w(:), mu_o(cons,:));      % implication = min (broadcast col x row)
agg = max(clipped(act,:), [], 1);       % aggregation = max
a_star = sum(xg(:).*agg(:))/sum(agg(:));   % centroid (scalar)
fis_out = evalfis(fis, [ex_e ex_r]);
fprintf('Worked example: centroid %.4f deg, evalfis %.4f deg\n', a_star, fis_out);

% ---------- metrics ----------
m_keep = (tt>=5 & tt<30);
keep_rmse = sqrt(mean(e(m_keep).^2));
keep_maxdev = max(abs(e(m_keep)));
m_chg = tt>=30;
overshoot = max(psi(m_chg)) - 20;
band = 0.5;
idx_out = find(abs(psi-20) > band & m_chg);
if isempty(idx_out), settle = 0; else, settle = tt(idx_out(end)) - 30; end
rud_rms = sqrt(mean(dact.^2));
rud_tv = sum(abs(diff(dact)));
rud_max = max(abs(dact));
M = struct('keep_rmse',keep_rmse,'keep_maxdev',keep_maxdev, ...
    'change_overshoot',overshoot,'settle_s',settle,'rudder_rms',rud_rms, ...
    'rudder_tv',rud_tv,'rudder_max',rud_max, ...
    'example_e',ex_e,'example_r',ex_r,'example_centroid',a_star,'example_evalfis',fis_out);
disp(M);
save('ship_results.mat','tt','psi','r','e','dcmd','dact','rf','wv','x','y','M','fis');
fid = fopen('metrics.json','w');
fprintf(fid,'{\n  "keep_rmse": %.4f,\n  "keep_maxdev": %.4f,\n  "change_overshoot": %.4f,\n  "settle_s": %.2f,\n  "rudder_rms": %.4f,\n  "rudder_tv": %.4f,\n  "rudder_max": %.4f,\n  "example_centroid": %.4f,\n  "example_evalfis": %.4f\n}\n', ...
    keep_rmse,keep_maxdev,overshoot,settle,rud_rms,rud_tv,rud_max,a_star,fis_out);
fclose(fid);

% ---------- figures ----------
if ~exist('figures','dir'), mkdir('figures'); end
blue=[0 0.447 0.741]; orange=[0.85 0.325 0.098]; grey=[0.4 0.4 0.4];

f=figure('Position',[100 100 900 420]);
plot(tt,rf,'--','Color',grey,'LineWidth',1.4); hold on;
plot(tt,psi,'Color',blue,'LineWidth',1.6);
xlabel('Time (s)'); ylabel('Heading (deg)'); grid on;
legend('Reference','Fuzzy autopilot','Location','southeast');
title('Course keeping in waves + 20 deg course change');
exportgraphics(f,'figures/fig_heading.png','Resolution',150); close(f);

f=figure('Position',[100 100 900 420]);
plot(tt,dcmd,'Color',[0.55 0.75 0.9],'LineWidth',1.0); hold on;
plot(tt,dact,'Color',blue,'LineWidth',1.4);
plot(tt,wv,'--','Color',orange,'LineWidth',1.0);
xlabel('Time (s)'); ylabel('Rudder (deg)'); grid on;
legend('FLC command','Actual rudder (servo)','Wave disturbance (equiv.)','Location','northeast');
title('Rudder activity vs wave disturbance');
exportgraphics(f,'figures/fig_rudder.png','Resolution',150); close(f);

f=figure('Position',[100 100 700 520]);
xr = cumsum([0; 6*sin(rf(1:end-1)*pi/180).*diff(tt)]);
yr = cumsum([0; 6*cos(rf(1:end-1)*pi/180).*diff(tt)]);
plot(xr,yr,'--','Color',grey,'LineWidth',1.4); hold on;
plot(x,y,'Color',blue,'LineWidth',1.6);
axis equal; grid on; xlabel('East (m)'); ylabel('North (m)');
legend('Planned course','Actual track','Location','northwest');
title('Track over ground (V = 6 m/s)');
exportgraphics(f,'figures/fig_track.png','Resolution',150); close(f);

f=figure('Position',[100 100 900 620]);
tiledlayout(3,1); nexttile; plotmf(fis,'input',1); title('Input e: heading error (deg)');
nexttile; plotmf(fis,'input',2); title('Input r: yaw rate (deg/s)');
nexttile; plotmf(fis,'output',1); title('Output \delta_{cmd}: rudder (deg)');
exportgraphics(f,'figures/fig_mf.png','Resolution',150); close(f);

f=figure('Position',[100 100 700 520]);
gensurf(fis); title('Control surface: rudder command vs (e, r)');
exportgraphics(f,'figures/fig_surface.png','Resolution',150); close(f);

f=figure('Position',[100 100 760 420]);
area(xg,agg,'FaceColor',[0.72 0.83 0.92],'EdgeColor',blue,'LineWidth',1.2); hold on;
xline(a_star,'--','Color',orange,'LineWidth',1.8,'Label',sprintf('centroid = %.2f deg',a_star));
xlabel('Rudder command (deg)'); ylabel('Aggregated membership'); grid on;
title(sprintf('Aggregation of Outputs: e = %.0f deg, r = %.1f deg/s',ex_e,ex_r));
exportgraphics(f,'figures/fig_aggregation.png','Resolution',150); close(f);

open_system('ShipAutopilot');
print('-sShipAutopilot','-dpng','-r150','figures/fig_model.png');
fprintf('All figures exported to figures/\n');
