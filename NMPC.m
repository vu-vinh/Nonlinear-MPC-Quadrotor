clc; clearvars
%% ==== Position NMPC ====

nlmpcobj_pos = nlmpc(6,6,'MV', 1:3,'MD',4:6);
nlmpcobj_pos.Model.StateFcn = "PosStateFcn";
nlmpcobj_pos.Model.IsContinuousTime = true;

Ts_pos = 0.05;
p_pos = 5;
c_pos = 3;
nlmpcobj_pos.Ts = Ts_pos;
nlmpcobj_pos.PredictionHorizon = p_pos;
nlmpcobj_pos.ControlHorizon = c_pos;

%% Saturation of Manipulated Variables

nlmpcobj_pos.MV(1).Min = -5;
nlmpcobj_pos.MV(1).Max = 5;

nlmpcobj_pos.MV(2).Min = -5;
nlmpcobj_pos.MV(2).Max = 5;

nlmpcobj_pos.MV(3).Min = -10;
nlmpcobj_pos.MV(3).Max = 10;

nlmpcobj_pos.MV(1).ScaleFactor = 10;
nlmpcobj_pos.MV(2).ScaleFactor = 10;
nlmpcobj_pos.MV(3).ScaleFactor = 20;

nlmpcobj_pos.OV(1).ScaleFactor = 5;
nlmpcobj_pos.OV(2).ScaleFactor = 5;
nlmpcobj_pos.OV(3).ScaleFactor = 10;
nlmpcobj_pos.OV(4).ScaleFactor = 3;
nlmpcobj_pos.OV(5).ScaleFactor = 3;
nlmpcobj_pos.OV(6).ScaleFactor = 3;

%% Tunning MV and OV

nlmpcobj_pos.Weights.ManipulatedVariablesRate = [0.4 0.4 0.2];
nlmpcobj_pos.Weights.OutputVariables = [0.7 0.7 4.0 0.15 0.15 0.3];
nlmpcobj_pos.Optimization.SolverOptions.MaxIterations = 30;

%% Validation

dx = 0;
dy = 0;
dz = 0;
validateFcns(nlmpcobj_pos, zeros(6,1), zeros(3,1), zeros(1,3), {});

%% ==== Attitude NMPC ====

nlmpcobj_att = nlmpc(6,6,'MV', 1:3,'MD',4:6);
nlmpcobj_att.Model.StateFcn = "AttStateFcn";
nlmpcobj_att.Model.IsContinuousTime = true;
nlmpcobj_att.Model.NumberOfParameters = 1;

Ts_att = 0.05;
p_att = 5;
c_att = 3;
nlmpcobj_att.Ts = Ts_att;
nlmpcobj_att.PredictionHorizon = p_att;
nlmpcobj_att.ControlHorizon = c_att;

%% Saturation of Manipulated Variables

nlmpcobj_att.MV(1).Min = -1;
nlmpcobj_att.MV(1).Max = 1;

nlmpcobj_att.MV(2).Min = -0.5;
nlmpcobj_att.MV(2).Max = 1;

nlmpcobj_att.MV(3).Min = -0.5;
nlmpcobj_att.MV(3).Max = 0.5;

nlmpcobj_att.OV(1).Min = -17*pi/36;
nlmpcobj_att.OV(1).Max = 17*pi/36;
nlmpcobj_att.OV(2).Min = -17*pi/36;
nlmpcobj_att.OV(2).Max = 17*pi/36;
nlmpcobj_att.OV(3).Min = -pi/2;
nlmpcobj_att.OV(3).Max = pi/2;

nlmpcobj_att.MV(1).ScaleFactor = 2;
nlmpcobj_att.MV(2).ScaleFactor = 1.5;
nlmpcobj_att.MV(3).ScaleFactor = 1;

nlmpcobj_att.OV(1).ScaleFactor = 17*pi/18;
nlmpcobj_att.OV(2).ScaleFactor = 17*pi/18;
nlmpcobj_att.OV(3).ScaleFactor = pi;
nlmpcobj_att.OV(4).ScaleFactor = 2;
nlmpcobj_att.OV(5).ScaleFactor = 2;
nlmpcobj_att.OV(6).ScaleFactor = 2;

%% Tunning MV and OV

nlmpcobj_att.Weights.ManipulatedVariablesRate = [0.3 0.3 0.15];
nlmpcobj_att.Weights.OutputVariables = [5 5 3 0.2 0.2 0.15];
nlmpcobj_att.Optimization.SolverOptions.MaxIterations = 30;

T = 9.81*1.121;
validateFcns(nlmpcobj_att, zeros(6,1), zeros(3,1), zeros(1,3), {T});
createParameterBus(nlmpcobj_att,'NLMPC_Quadrotor/Nonlinear MPC Controller1', ...
'myBusObject_att', {T});

%% Build MEX file

x0_pos  = zeros(6,1);
mv0_pos = zeros(3,1);
[coreData, onlineData] = getCodeGenerationData(nlmpcobj_pos, x0_pos, mv0_pos);
mexFcn = buildMEX(nlmpcobj_pos, 'nlmpcobj_posMEX', coreData, onlineData);

x0_att  = zeros(6,1);
mv0_att = zeros(3,1);
params_att = {T};
[coreData1, onlineData1] = getCodeGenerationData(nlmpcobj_att, x0_att, mv0_att, params_att);
mexFcn1 = buildMEX(nlmpcobj_att, 'nlmpcobj_attMEX', coreData1, onlineData1);