% EXPORT_WEB_DATA  Export the recorded MATLAB/Simulink run for web playback.
%   Reads ship_results.mat (produced by run_ship_sim.m, ode4 / 0.01 s / 100 s)
%   and writes web_data.json: the exact Simulink signals down-sampled to 0.25 s
%   for browser playback. Full-resolution data stays in ship_results.mat.
%   Run:  matlab -sd <this folder> -batch "export_web_data"
root = fileparts(mfilename('fullpath'));
if isempty(root), root = pwd; end
S = load(fullfile(root,'ship_results.mat'));
idx = 1:25:numel(S.t);                 % 0.01 s -> 0.25 s
D = struct();
D.dt = 0.25;
D.n  = numel(idx);
D.source = 'ship_results.mat (Simulink ShipAutopilot.slx, ode4, fixed step 0.01 s, 100 s)';
D.ref  = round(S.ref(idx),2);
D.psi  = round(S.psi(idx),2);
D.r    = round(S.r(idx),2);
D.dcmd = round(S.dcmd(idx),2);
D.dact = round(S.dact(idx),2);
D.wave = round(S.wave(idx),2);
D.x    = round(S.x(idx),1);
D.y    = round(S.y(idx),1);
xr = cumtrapz(S.t, 6*sind(S.ref));
yr = cumtrapz(S.t, 6*cosd(S.ref));
D.xr = round(xr(idx),1);
D.yr = round(yr(idx),1);
fid = fopen(fullfile(root,'web_data.json'),'w');
fprintf(fid,'%s',jsonencode(D)); fclose(fid);
fprintf('web_data.json written: %d samples, dt = %.2f s\n', D.n, D.dt);
