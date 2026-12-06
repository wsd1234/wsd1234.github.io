% BUILD_FIS_SHIP  Fuzzy inference system for the ship course-keeping autopilot.
%   Inputs : e  heading error   [deg]    range [-30, 30]
%            r  yaw rate        [deg/s]  range [-2, 2]
%   Output : delta_cmd rudder command [deg] range [-35, 35]
%   Convention: positive rudder = starboard turn = heading increases.
%   Course: MAEG5735 - Fuzzy Logic Controller Design project.

fis = mamfis('Name','ship_autopilot');

% ---- Input 1: heading error e (deg) ----
fis = addInput(fis, [-30 30], 'Name', 'e');
fis = addMF(fis, 'e', 'trapmf', [-30 -30 -18 -9], 'Name', 'NB');
fis = addMF(fis, 'e', 'trimf',  [-18 -9 0],      'Name', 'NS');
fis = addMF(fis, 'e', 'trimf',  [-9 0 9],        'Name', 'ZE');
fis = addMF(fis, 'e', 'trimf',  [0 9 18],        'Name', 'PS');
fis = addMF(fis, 'e', 'trapmf', [9 18 30 30],    'Name', 'PB');

% ---- Input 2: yaw rate r (deg/s) ----
fis = addInput(fis, [-2 2], 'Name', 'r');
fis = addMF(fis, 'r', 'trapmf', [-2 -2 -1.2 -0.6], 'Name', 'NB');
fis = addMF(fis, 'r', 'trimf',  [-1.2 -0.6 0],     'Name', 'NS');
fis = addMF(fis, 'r', 'trimf',  [-0.6 0 0.6],      'Name', 'ZE');
fis = addMF(fis, 'r', 'trimf',  [0 0.6 1.2],       'Name', 'PS');
fis = addMF(fis, 'r', 'trapmf', [0.6 1.2 2 2],     'Name', 'PB');

% ---- Output: rudder command delta_cmd (deg) ----
fis = addOutput(fis, [-35 35], 'Name', 'delta_cmd');
fis = addMF(fis, 'delta_cmd', 'trapmf', [-35 -35 -28 -14], 'Name', 'NB');
fis = addMF(fis, 'delta_cmd', 'trimf',  [-28 -14 0],      'Name', 'NS');
fis = addMF(fis, 'delta_cmd', 'trimf',  [-14 0 14],       'Name', 'ZE');
fis = addMF(fis, 'delta_cmd', 'trimf',  [0 14 28],        'Name', 'PS');
fis = addMF(fis, 'delta_cmd', 'trapmf', [14 28 35 35],    'Name', 'PB');

% ---- Rule base (25 rules), Mamdani min-max, centroid defuzz ----
% rows = e (NB..PB), columns = r (NB..PB); entry = output MF index 1..5
ruleTable = [3 2 1 1 1;
             4 3 2 1 1;
             5 4 3 2 1;
             5 5 4 3 2;
             5 5 5 4 3];
[ri, rj] = ndgrid(1:5, 1:5);          % rule k: e=ri(k), r=rj(k), out=ruleTable(ri,rj)
ruleList = [ri(:), rj(:), ruleTable(sub2ind([5 5], ri(:), rj(:))), ones(25,1), ones(25,1)];
fis = addRule(fis, ruleList);
fis = setfisOptions(fis, 'AndMethod','min', 'OrMethod','max', ...
    'ImplicationMethod','min', 'AggregationMethod','max', 'DefuzzificationMethod','centroid');
