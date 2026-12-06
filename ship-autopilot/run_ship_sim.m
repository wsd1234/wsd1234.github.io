% RUN_SHIP_SIM  Build FIS + Simulink ship autopilot, run, export figures/metrics.
%   Also produces the worked-example figures for the four inference stages:
%   Fuzzification -> Rule Evaluation -> Aggregation -> Defuzzification.
%   Run:  matlab -sd <this folder> -batch "run_ship_sim"
root = fileparts(mfilename('fullpath'));
if isempty(root), root = pwd; end
figdir = fullfile(root,'figures');
if ~exist(figdir,'dir'), mkdir(figdir); end

% ---------- build & simulate ----------
fis = build_fis_ship();
writeFIS(fis, fullfile(root,'fis_ship'));
mdl = build_ship_model(fis);
save_system(mdl, fullfile(root,'ShipAutopilot.slx'));
out = sim(mdl);
fprintf('Simulation finished.\n');

t    = out.ref.Time;
ref  = out.ref.Data;   psi = out.psi.Data;  r = out.r.Data;
e    = out.e.Data;     dcmd = out.dcmd.Data; dact = out.dact.Data;
wave = out.wave.Data;  x = out.x.Data;      y = out.y.Data;

% ---------- metrics ----------
M = struct();
kw = t>=5 & t<30;                       % course-keeping window
M.keep_rmse   = sqrt(mean(e(kw).^2));
M.keep_maxdev = max(abs(e(kw)));
cw = t>=30;
M.change_overshoot = max(psi(cw)-20);
idx = find(cw & abs(psi-20)>0.5, 1, 'last');
if isempty(idx), M.settle_s = 0; else, M.settle_s = t(idx)-30; end
M.rudder_rms = sqrt(mean(dact.^2));
M.rudder_tv  = sum(abs(diff(dact)));    % total rudder travel (wear proxy)
M.rudder_max = max(abs(dact));

% ---------- worked example for the 4 inference stages ----------
ex_e = -8; ex_r = -0.6;                 % heading 8 deg off target, already turning back
mf1 = fis.Inputs(1).MembershipFunctions;
mf2 = fis.Inputs(2).MembershipFunctions;
mfo = fis.Outputs(1).MembershipFunctions;
mu_e = arrayfun(@(m) evalmf(m, ex_e), mf1);
mu_r = arrayfun(@(m) evalmf(m, ex_r), mf2);
ante = reshape([fis.Rules.Antecedent],2,[])';
cons = [fis.Rules.Consequent]';
w = min(mu_e(ante(:,1)), mu_r(ante(:,2)));
xg = (-35:0.2:35)';
mu_o = zeros(numel(mfo),numel(xg));
for k = 1:numel(mfo)
    mu_o(k,:) = evalmf(mfo(k), xg);
end
clipped = min(w(:), mu_o(cons,:));      % implication = min (broadcast col x row)
agg = max(clipped,[],1);                % aggregation = max
a_star = sum(xg(:).*agg(:))/sum(agg(:));   % centroid (scalar)
a_check = evalfis(fis,[ex_e ex_r]);
M.ex_e = ex_e; M.ex_r = ex_r;
M.ex_mu_e = mu_e; M.ex_mu_r = mu_r;
M.ex_w = w; M.ex_cons = cons;
M.ex_centroid = a_star; M.ex_evalfis = a_check;
[ws,order] = sort(w,'descend');
M.ex_top_rules = order(ws>0); M.ex_top_w = ws(ws>0);
fprintf('Example: e=%g deg, r=%g deg/s -> centroid %.3f deg (evalfis %.3f)\n', ...
    ex_e, ex_r, a_star, a_check);

save(fullfile(root,'ship_results.mat'),'t','ref','psi','r','e','dcmd','dact','wave','x','y','M');
fid = fopen(fullfile(root,'metrics.json'),'w');
fprintf(fid,'%s',jsonencode(M,'PrettyPrint',true)); fclose(fid);
disp(M);

% ---------- figures ----------
set(groot,'defaultAxesFontSize',13,'defaultLineLineWidth',1.8,'defaultFigureColor','w');
Cb = [0 0.447 0.741]; Ck = [0.25 0.25 0.25]; Cr = [0.85 0.325 0.098];

f1 = figure('Position',[50 50 1500 420],'Visible','off');
tiledlayout(1,3,'TileSpacing','compact','Padding','compact');
nexttile; plotmf(fis,'input',1);  title('Input 1: Heading Error e (deg)');
nexttile; plotmf(fis,'input',2);  title('Input 2: Yaw Rate r (deg/s)');
nexttile; plotmf(fis,'output',1); title('Output: Rudder \delta_{cmd} (deg)');
exportgraphics(f1,fullfile(figdir,'fig_mf.png'),'Resolution',200);

f2 = figure('Position',[50 50 760 560],'Visible','off');
gensurf(fis); title('Fuzzy Control Surface (25 rules)');
exportgraphics(f2,fullfile(figdir,'fig_surface.png'),'Resolution',200);

f3 = figure('Position',[50 50 980 460],'Visible','off');
plot(t,ref,'--','Color',Ck); hold on; plot(t,psi,'Color',Cb);
xlabel('Time (s)'); ylabel('Heading (deg)');
legend('Reference course','Fuzzy autopilot','Location','northwest');
title('Course Keeping in Waves + 20\circ Course Change'); grid on; xlim([0 100]);
exportgraphics(f3,fullfile(figdir,'fig_heading.png'),'Resolution',200);

f4 = figure('Position',[50 50 980 460],'Visible','off');
plot(t,dcmd,'Color',[0.55 0.75 0.9]); hold on;
plot(t,dact,'Color',Cb); plot(t,wave,':','Color',Cr);
xlabel('Time (s)'); ylabel('Rudder angle (deg)');
legend('FLC command','Actual rudder (servo)','Wave disturbance (equiv.)','Location','northeast');
title('Rudder Activity and Wave Disturbance'); grid on; xlim([0 100]);
exportgraphics(f4,fullfile(figdir,'fig_rudder.png'),'Resolution',200);

f5 = figure('Position',[50 50 760 620],'Visible','off');
xr = cumtrapz(t,6*sind(ref)); yr = cumtrapz(t,6*cosd(ref));
plot(xr,yr,'--','Color',Ck); hold on; plot(x,y,'Color',Cb);
axis equal; grid on; xlabel('East (m)'); ylabel('North (m)');
legend('Planned course','Actual track (fuzzy)','Location','northwest');
title('Ship Track over Ground (V = 6 m/s)');
exportgraphics(f5,fullfile(figdir,'fig_track.png'),'Resolution',200);

% aggregation / defuzzification worked example
f6 = figure('Position',[50 50 980 480],'Visible','off');
area(xg,agg,'FaceColor',[0.72 0.85 0.95],'EdgeColor',Cb,'LineWidth',1.6); hold on;
for i = 1:25
    if w(i)>0
        plot(xg,clipped(i,:),'Color',[0.6 0.6 0.6],'LineWidth',0.8);
    end
end
xline(a_star,'--','Color',Cr,'LineWidth',2);
text(a_star+1,0.85,sprintf('centroid  \\delta* = %.2f\\circ',a_star),'Color',Cr,'FontSize',14,'FontWeight','bold');
xlabel('Rudder command (deg)'); ylabel('Membership');
title(sprintf('Stage 3-4: max-aggregation of fired rules and centroid (e = %g\\circ, r = %g\\circ/s)',ex_e,ex_r));
xlim([-35 35]); ylim([0 1]); grid on;
exportgraphics(f6,fullfile(figdir,'fig_aggregation.png'),'Resolution',200);

try
    print(['-s' mdl],'-dpng','-r150',fullfile(figdir,'fig_model.png'));
    fprintf('Model screenshot saved.\n');
catch ME
    fprintf('Model print failed: %s\n',ME.message);
end
fprintf('ALL DONE. Figures in %s\n',figdir);
