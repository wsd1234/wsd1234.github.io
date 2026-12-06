function fis = build_fis_ship()
% BUILD_FIS_SHIP  Mamdani FIS for a fuzzy ship autopilot (heading control).
%   Inputs : HeadErr  e = psi_ref - psi   [deg]    (-30 .. 30)
%            YawRate  r = dpsi/dt         [deg/s]  (-2 .. 2)
%   Output : Rudder   delta_cmd           [deg]    (-35 .. 35)
%   5 linguistic terms per variable (NB NS ZE PS PB), 25 Mamdani rules,
%   min-max inference, centroid defuzzification.
%   Sign convention: positive rudder = starboard turn = heading increase.
%
%   MAEG 5735 Course Project - Fuzzy Ship Autopilot, Shaodong Wang

fis = mamfis('Name','fis_ship', ...
    'AndMethod','min','OrMethod','max', ...
    'ImplicationMethod','min','AggregationMethod','max', ...
    'DefuzzificationMethod','centroid');

% ---------------- Input 1: heading error ----------------
fis = addInput(fis,[-30 30],'Name','HeadErr');
fis = addMF(fis,'HeadErr','trapmf',[-30 -30 -18 -9],'Name','NB');
fis = addMF(fis,'HeadErr','trimf',[-18 -9 0],'Name','NS');
fis = addMF(fis,'HeadErr','trimf',[-9 0 9],'Name','ZE');
fis = addMF(fis,'HeadErr','trimf',[0 9 18],'Name','PS');
fis = addMF(fis,'HeadErr','trapmf',[9 18 30 30],'Name','PB');

% ---------------- Input 2: yaw rate ----------------
fis = addInput(fis,[-2 2],'Name','YawRate');
fis = addMF(fis,'YawRate','trapmf',[-2 -2 -1.2 -0.6],'Name','NB');
fis = addMF(fis,'YawRate','trimf',[-1.2 -0.6 0],'Name','NS');
fis = addMF(fis,'YawRate','trimf',[-0.6 0 0.6],'Name','ZE');
fis = addMF(fis,'YawRate','trimf',[0 0.6 1.2],'Name','PS');
fis = addMF(fis,'YawRate','trapmf',[0.6 1.2 2 2],'Name','PB');

% ---------------- Output: rudder command ----------------
fis = addOutput(fis,[-35 35],'Name','Rudder');
fis = addMF(fis,'Rudder','trapmf',[-35 -35 -28 -14],'Name','NB');
fis = addMF(fis,'Rudder','trimf',[-28 -14 0],'Name','NS');
fis = addMF(fis,'Rudder','trimf',[-14 0 14],'Name','ZE');
fis = addMF(fis,'Rudder','trimf',[0 14 28],'Name','PS');
fis = addMF(fis,'Rudder','trapmf',[14 28 35 35],'Name','PB');

% ---------------- Rule base (25 rules) ----------------
% Rows: HeadErr NB..PB, Cols: YawRate NB..PB
% Helmsman logic: correct the error, but damp an existing turn.
% MF index: 1=NB 2=NS 3=ZE 4=PS 5=PB
ruleTable = [ ...
    3 2 1 1 1; ...   % e NB: need port turn; if already turning port fast -> ease
    4 3 2 1 1; ...   % e NS
    5 4 3 2 1; ...   % e ZE: pure damping (counter-rudder against yaw rate)
    5 5 4 3 2; ...   % e PS
    5 5 5 4 3];      % e PB: need starboard turn; if already turning stbd fast -> ease
[i1,i2] = ndgrid(1:5,1:5);
ruleList = [i1(:), i2(:), ruleTable(:), ones(25,1), ones(25,1)];  % weight 1, AND
fis = addRule(fis,ruleList);
end
