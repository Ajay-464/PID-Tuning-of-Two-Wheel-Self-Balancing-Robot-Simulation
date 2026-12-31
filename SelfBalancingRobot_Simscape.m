%% TWO-WHEEL SELF-BALANCING ROBOT - SIMSCAPE MULTIBODY (SolidWorks geometry)
% Builds + simulates a Simscape Multibody model of YOUR robot, using the
% dimensions read from the SolidWorks drawing:
%   plates 150 x 95 x 3 mm, 4 standoffs D6 (plate-to-plate 94 mm),
%   overall height 100 mm, wheel centre-to-centre 181 mm, wheel D~65 x 26 mm,
%   axle 11 mm below the lower plate.
%
% BEHAVIOUR
%   * The robot starts leaning (theta0) and a push is applied at t = tPush.
%   * A PID acting on tilt angle drives the axle forward/backward so the
%     body returns to 0 deg (upright).
%   * Both wheels roll without slipping (wheel angle = cart travel / radius),
%     so you SEE them rotate in Mechanics Explorer.
%
% REQUIRES: MATLAB + Simulink + Simscape + Simscape Multibody (R2019b+).
% RUN:      >> SelfBalancingRobot_Simscape
%
% MODEL STRUCTURE (matches your Bode script's cart-pendulum physics):
%   world --prismatic(X, force input)--> axle/cart (wheels + extra mass)
%         --revolute(Y = tilt)--------> body (plates, standoffs, motors,
%                                              battery, electronics)
% Body mass, CG height and inertia come from the solids you see below, and
% the PID gains are computed from those same numbers.
%
% SIGN: theta > 0 = leaning FORWARD (+X); force = +PID(theta - 0).
%
% Parameter names of Simscape blocks differ a little between releases; any
% parameter that cannot be set prints a WARNING telling you what to set by hand.

clear; clc; close all; bdclose all;

%% 1. GEOMETRY FROM THE DRAWING  [metres]   (X forward, Y = axle, Z up)
t_pl   = 0.003;              % plate thickness
Lx_pl  = 0.095;              % plate depth  (X)
Wy_pl  = 0.150;              % plate width  (Y)
H_tot  = 0.100;              % top of top plate to bottom of lower plate
z_low  = 0.011;              % lower-plate bottom above axle centre
r_w    = 0.0325;             % wheel radius (D ~ 65 mm)
w_w    = 0.026;              % wheel width
track  = 0.181;              % wheel centre-to-centre
r_so   = 0.003;              % standoff radius (D6)
so_x   = 0.0375;  so_y = 0.065;      % standoff positions (+/-)

z_lowTop = z_low + t_pl;                  % top of lower plate
z_topBot = z_low + H_tot - t_pl;          % bottom of top plate
z_topTop = z_low + H_tot;                 % top of top plate
L_so     = z_topBot - z_lowTop;           % standoff length (94 mm)

%% 2. MASSES [kg] -- ESTIMATES, REPLACE WITH MEASURED VALUES
rho_plate = 1200;            % acrylic-like plates [kg/m^3]
rho_so    = 2700;            % aluminium standoffs
m_motor   = 0.090;           % each gear motor
m_batt    = 0.120;           % battery pack on lower plate
m_elec    = 0.060;           % ESP8266 + L298N + MPU6050 on top plate
m_wheel   = 0.050;           % each wheel + tyre
M_extra   = 0.100;           % extra mass moving with the axle (gearbox/rotor reflected)
b         = 0.05;            % viscous friction of the axle motion [N*s/m]

KforcePerPWM = 0.02;         % [N per PWM count]  (PLACEHOLDER - measure!)
PWM_MAX      = 255;

%% 3. SIMULATION SETTINGS
theta0 = deg2rad(5);         % initial lean [rad]
tStop  = 8;                  % [s]
tPush  = 3.0;                % time of disturbance push [s]
Fpush  = 2.0;                % push force on the axle [N]   (set 0 to disable)
dPush  = 0.10;               % push duration [s]
mdl    = 'SelfBalancingRobot_SM';

%% 4. BODY COMPONENT TABLE  (kind, centre [X Y Z above axle], dims, mass)
%   brick : dims = [X Y Z]        cylZ : dims = [radius length] (vertical)
c = struct('name',{},'kind',{},'c',{},'d',{},'m',{},'col',{});
vol_pl = Lx_pl*Wy_pl*t_pl;
c(end+1) = mk('LowerPlate','brick',[0 0 z_low+t_pl/2],[Lx_pl Wy_pl t_pl],rho_plate*vol_pl,[0.65 0.65 0.75]);
c(end+1) = mk('TopPlate'  ,'brick',[0 0 z_topTop-t_pl/2],[Lx_pl Wy_pl t_pl],rho_plate*vol_pl,[0.65 0.65 0.75]);
k = 0;
for sx = [-1 1]
  for sy = [-1 1]
    k = k+1;
    c(end+1) = mk(sprintf('Standoff%d',k),'cylZ',[sx*so_x sy*so_y (z_lowTop+z_topBot)/2], ...
                  [r_so L_so], rho_so*pi*r_so^2*L_so,[0.7 0.7 0.7]); %#ok<SAGROW>
  end
end
c(end+1) = mk('MotorL','brick',[0 -0.066 0],[0.030 0.022 0.022],m_motor,[0.1 0.1 0.1]);
c(end+1) = mk('MotorR','brick',[0 +0.066 0],[0.030 0.022 0.022],m_motor,[0.1 0.1 0.1]);
c(end+1) = mk('Battery','brick',[0 0 z_lowTop+0.010],[0.070 0.040 0.020],m_batt,[0.2 0.4 0.8]);
c(end+1) = mk('Electronics','brick',[0 0 z_topTop+0.010],[0.060 0.050 0.020],m_elec,[0.1 0.6 0.2]);

%% 5. ANALYTIC PARAMETERS (same physics as Simscape computes) + PID DESIGN
mb = 0; mz = 0; Iax = 0;
for i = 1:numel(c)
    mi = c(i).m;  ci = c(i).c;  di = c(i).d;
    if strcmp(c(i).kind,'brick'), Iown = mi/12*(di(1)^2 + di(3)^2);
    else,                          Iown = mi/12*(3*di(1)^2 + di(2)^2); end
    mb  = mb + mi;   mz = mz + mi*ci(3);
    Iax = Iax + Iown + mi*(ci(1)^2 + ci(3)^2);
end
m_body = mb;  l = mz/mb;  B = Iax;                % B = I + m*l^2 (inertia about axle)
Mcart  = 2*m_wheel + M_extra;
g = 9.81;  A = Mcart + m_body;  q = A*B - (m_body*l)^2;

% PID in FORCE units [N/rad], then converted to PWM/rad
Kp_F = 3*A*g;   Ki_F = Kp_F/10;   Kd_F = Kp_F/10;
Kp = Kp_F/KforcePerPWM;  Ki = Ki_F/KforcePerPWM;  Kd = Kd_F/KforcePerPWM;  Nf = 100;

% closed-loop characteristic polynomial of cart-pendulum + PID (ideal D)
cl = [q, b*B + m_body*l*Kd_F, m_body*l*Kp_F - A*m_body*g*l, m_body*l*Ki_F - b*m_body*g*l];
fprintf('\n===== PARAMETERS FROM GEOMETRY =====\n');
fprintf('Body mass m = %.3f kg, CG height l = %.1f mm, inertia about axle = %.3e kg*m^2\n', m_body, l*1e3, B);
fprintf('Axle (cart) mass M = %.3f kg, total = %.3f kg\n', Mcart, A);
fprintf('PID: Kp = %.1f, Ki = %.1f, Kd = %.1f PWM/rad  (= %.1f, %.1f, %.2f N/rad)\n', Kp, Ki, Kd, Kp_F, Ki_F, Kd_F);
fprintf('Closed-loop poles (linear model):\n'); disp(roots(cl));
if any(real(roots(cl)) >= 0), warning('Linear model is not stable with these gains - retune.'); end

%% 6. CREATE MODEL + ENVIRONMENT
new_system(mdl); open_system(mdl);
set_param(mdl,'SolverType','Variable-step','Solver','ode23t', ...
              'StopTime',num2str(tStop),'MaxStep','0.005');
L = 'sm_lib/';

add_block([L 'Frames and Transforms/World Frame'],        [mdl '/World']);
add_block([L 'Utilities/Mechanism Configuration'],        [mdl '/MechCfg']);
add_block('nesl_utility/Solver Configuration',            [mdl '/SolverCfg']);
add_line(mdl, pn(mdl,'World'), pn(mdl,'MechCfg'));
add_line(mdl, pn(mdl,'World'), pn(mdl,'SolverCfg'));

% ground (visual only, wheels roll on it kinematically)
add_block([L 'Frames and Transforms/Rigid Transform'], [mdl '/T_Ground']);
setp([mdl '/T_Ground'],'TranslationMethod','Cartesian');
setp([mdl '/T_Ground'],'TranslationCartesianOffset','[0 0 -0.005]');
setp([mdl '/T_Ground'],{'TranslationCartesianOffsetUnits','TranslationCartesianOffsetUnit'},'m');
add_block([L 'Body Elements/Brick Solid'], [mdl '/Ground']);
setp([mdl '/Ground'],{'BrickDimensions','Dimensions'},'[3 1.5 0.01]');
setp([mdl '/Ground'],{'BrickDimensionsUnits','DimensionsUnits'},'m');
setp([mdl '/Ground'],'GraphicDiffuseColor','[0.85 0.85 0.8]');
add_line(mdl,pn(mdl,'World'),'T_Ground/LConn1');
add_line(mdl,'T_Ground/RConn1',pn(mdl,'Ground'));

%% 7. KINEMATIC CHAIN  world -> cart(X) -> tilt(Y)
% T1: lift axle to wheel radius and rotate so prismatic Z-axis = world +X
add_block([L 'Frames and Transforms/Rigid Transform'], [mdl '/T1_AlignX']);
setp([mdl '/T1_AlignX'],'TranslationMethod','Cartesian');
setp([mdl '/T1_AlignX'],'TranslationCartesianOffset',sprintf('[0 0 %g]',r_w));
setp([mdl '/T1_AlignX'],{'TranslationCartesianOffsetUnits','TranslationCartesianOffsetUnit'},'m');
setp([mdl '/T1_AlignX'],'RotationMethod','StandardAxis');
setp([mdl '/T1_AlignX'],'RotationStandardAxis','+Y');
setp([mdl '/T1_AlignX'],'RotationAngle','90');
setp([mdl '/T1_AlignX'],{'RotationAngleUnits','RotationAngleUnit'},'deg');

add_block([L 'Joints/Prismatic Joint'], [mdl '/CartJoint']);
setp([mdl '/CartJoint'],'ForceActuationMode','InputForce');
setp([mdl '/CartJoint'],'SensePosition','on');
setp([mdl '/CartJoint'],'DampingCoefficient',num2str(b));
setp([mdl '/CartJoint'],{'DampingCoefficientUnits','DampingCoefficientUnit'},'N*s/m');

add_block([L 'Body Elements/Inertia'], [mdl '/CartMass']);       % extra axle mass
setp([mdl '/CartMass'],{'Type','InertiaType'},'Custom');
setp([mdl '/CartMass'],'Mass',num2str(M_extra));
setp([mdl '/CartMass'],'CenterOfMass','[0 0 0]');
setp([mdl '/CartMass'],'MomentsOfInertia','[1e-5 1e-5 1e-5]');
setp([mdl '/CartMass'],'ProductsOfInertia','[0 0 0]');

% T2: rotate so revolute Z-axis = world +Y (axle / pitch axis)
add_block([L 'Frames and Transforms/Rigid Transform'], [mdl '/T2_AlignY']);
setp([mdl '/T2_AlignY'],'RotationMethod','StandardAxis');
setp([mdl '/T2_AlignY'],'RotationStandardAxis','+X');
setp([mdl '/T2_AlignY'],'RotationAngle','-90');
setp([mdl '/T2_AlignY'],{'RotationAngleUnits','RotationAngleUnit'},'deg');

add_block([L 'Joints/Revolute Joint'], [mdl '/PitchJoint']);
setp([mdl '/PitchJoint'],'SensePosition','on');
setp([mdl '/PitchJoint'],'PositionTargetSpecify','on');
setp([mdl '/PitchJoint'],'PositionTargetValue',num2str(theta0));
setp([mdl '/PitchJoint'],{'PositionTargetValueUnits','PositionTargetValueUnit'},'rad');
setp([mdl '/PitchJoint'],'PositionTargetPriority','High');

add_line(mdl,pn(mdl,'World'),'T1_AlignX/LConn1');
add_line(mdl,'T1_AlignX/RConn1','CartJoint/LConn1');
add_line(mdl,'CartJoint/RConn1','T2_AlignY/LConn1');
add_line(mdl,'CartJoint/RConn1',pn(mdl,'CartMass'));
add_line(mdl,'T2_AlignY/RConn1','PitchJoint/LConn1');

%% 8. ROBOT BODY (rigidly attached to the tilt joint)
for i = 1:numel(c)
    addSolidBody(mdl, c(i), 'PitchJoint/RConn1');
end

%% 9. WHEELS (spin about the axle, follow the cart by rolling kinematics)
Kw = 0.2;  Cw = 0.01;                      % wheel servo stiffness / damping
vol_w  = pi*r_w^2*w_w;
tags = {'L','R'};  sgn = [-1 1];
add_block('simulink/Math Operations/Gain',[mdl '/InvR'],'Gain',num2str(1/r_w)); % x -> wheel angle
for k = 1:2
    tg = tags{k};
    add_block([L 'Frames and Transforms/Rigid Transform'],[mdl '/Tw' tg]);
    setp([mdl '/Tw' tg],'TranslationMethod','Cartesian');
    setp([mdl '/Tw' tg],'TranslationCartesianOffset',sprintf('[0 0 %g]',sgn(k)*track/2));
    setp([mdl '/Tw' tg],{'TranslationCartesianOffsetUnits','TranslationCartesianOffsetUnit'},'m');

    add_block([L 'Joints/Revolute Joint'],[mdl '/WJ' tg]);
    setp([mdl '/WJ' tg],'TorqueActuationMode','InputTorque');
    setp([mdl '/WJ' tg],'SensePosition','on');
    setp([mdl '/WJ' tg],'DampingCoefficient',num2str(Cw));
    setp([mdl '/WJ' tg],{'DampingCoefficientUnits','DampingCoefficientUnit'},'N*m*s/rad');

    add_block([L 'Body Elements/Cylindrical Solid'],[mdl '/Wheel' tg]);
    setp([mdl '/Wheel' tg],'Radius',num2str(r_w));
    setp([mdl '/Wheel' tg],{'RadiusUnits','RadiusUnit'},'m');
    setp([mdl '/Wheel' tg],'Length',num2str(w_w));
    setp([mdl '/Wheel' tg],{'LengthUnits','LengthUnit'},'m');
    setp([mdl '/Wheel' tg],'Density',num2str(m_wheel/vol_w));
    setp([mdl '/Wheel' tg],{'DensityUnits','DensityUnit'},'kg/m^3');
    setp([mdl '/Wheel' tg],'GraphicDiffuseColor','[0.95 0.85 0.1]');

    add_line(mdl,'T2_AlignY/RConn1',['Tw' tg '/LConn1']);
    add_line(mdl,['Tw' tg '/RConn1'],['WJ' tg '/LConn1']);
    add_line(mdl,['WJ' tg '/RConn1'],pn(mdl,['Wheel' tg]));

    % servo: torque = Kw*(x/r - wheelAngle)   (+ joint damping Cw)
    add_block('nesl_utility/PS-Simulink Converter',[mdl '/phi' tg '_PS2S']);
    setp([mdl '/phi' tg '_PS2S'],{'Unit','OutputSignalUnit'},'rad');
    add_block('simulink/Math Operations/Sum',[mdl '/WErr' tg],'Inputs','+-');
    add_block('simulink/Math Operations/Gain',[mdl '/Kw' tg],'Gain',num2str(Kw));
    add_block('nesl_utility/Simulink-PS Converter',[mdl '/Tq' tg '_S2PS']);
    setp([mdl '/Tq' tg '_S2PS'],{'Unit','InputSignalUnit'},'N*m');
    add_line(mdl,['WJ' tg '/RConn2'],['phi' tg '_PS2S/LConn1']);
    add_line(mdl,'InvR/1',['WErr' tg '/1']);
    add_line(mdl,['phi' tg '_PS2S/1'],['WErr' tg '/2']);
    add_line(mdl,['WErr' tg '/1'],['Kw' tg '/1']);
    add_line(mdl,['Kw' tg '/1'],['Tq' tg '_S2PS/1']);
    add_line(mdl,['Tq' tg '_S2PS/RConn1'],['WJ' tg '/LConn2']);
end

%% 10. BALANCE CONTROLLER
add_block('nesl_utility/PS-Simulink Converter',[mdl '/theta_PS2S']);
setp([mdl '/theta_PS2S'],{'Unit','OutputSignalUnit'},'rad');
add_line(mdl,'PitchJoint/RConn2','theta_PS2S/LConn1');

add_block('nesl_utility/PS-Simulink Converter',[mdl '/x_PS2S']);
setp([mdl '/x_PS2S'],{'Unit','OutputSignalUnit'},'m');
add_line(mdl,'CartJoint/RConn2','x_PS2S/LConn1');
add_line(mdl,'x_PS2S/1','InvR/1');

add_block('simulink/Sources/Constant',[mdl '/theta_ref'],'Value','0');        % upright = 0 deg
add_block('simulink/Math Operations/Sum',[mdl '/Err'],'Inputs','+-');
add_block('simulink/Continuous/PID Controller',[mdl '/PID']);
set_param([mdl '/PID'],'Controller','PID','TimeDomain','Continuous-time', ...
    'P',num2str(Kp),'I',num2str(Ki),'D',num2str(Kd),'N',num2str(Nf),'UseFilter','on');
add_block('simulink/Discontinuities/Saturation',[mdl '/PWM_Sat'], ...
    'UpperLimit',num2str(PWM_MAX),'LowerLimit',num2str(-PWM_MAX));
add_block('simulink/Math Operations/Gain',[mdl '/PWM2Force'],'Gain',num2str(KforcePerPWM));
add_block('simulink/Sources/Pulse Generator',[mdl '/Push'],'PulseType','Time based', ...
    'Amplitude',num2str(Fpush),'Period','100','PulseWidth',num2str(100*dPush/100), ...
    'PhaseDelay',num2str(tPush));
add_block('simulink/Math Operations/Sum',[mdl '/ForceSum'],'Inputs','++');
add_block('nesl_utility/Simulink-PS Converter',[mdl '/F_S2PS']);
setp([mdl '/F_S2PS'],{'Unit','InputSignalUnit'},'N');

add_line(mdl,'theta_PS2S/1','Err/1');
add_line(mdl,'theta_ref/1','Err/2');
add_line(mdl,'Err/1','PID/1');
add_line(mdl,'PID/1','PWM_Sat/1');
add_line(mdl,'PWM_Sat/1','PWM2Force/1');
add_line(mdl,'PWM2Force/1','ForceSum/1');
add_line(mdl,'Push/1','ForceSum/2');
add_line(mdl,'ForceSum/1','F_S2PS/1');
add_line(mdl,'F_S2PS/RConn1','CartJoint/LConn2');

%% 11. LOGGING
logs = {'theta_PS2S','theta_out'; 'x_PS2S','x_out'; 'PWM_Sat','pwm_out'; 'phiL_PS2S','phiL_out'};
for i = 1:size(logs,1)
    add_block('simulink/Sinks/To Workspace',[mdl '/TW_' logs{i,2}],'VariableName',logs{i,2}, ...
              'SaveFormat','Timeseries');
    add_line(mdl,[logs{i,1} '/1'],['TW_' logs{i,2} '/1']);
end

try, Simulink.BlockDiagram.arrangeSystem(mdl); catch, end
save_system(mdl);
fprintf('\nModel "%s" built and saved.\n', mdl);

%% 12. SIMULATE + PLOT
out = sim(mdl);
th = out.theta_out; x = out.x_out; u = out.pwm_out; ph = out.phiL_out;

figure('Color','w','Name','Self-balancing robot');
subplot(4,1,1); plot(th.Time, rad2deg(th.Data),'LineWidth',1.4); grid on; yline(0,'k--');
ylabel('Tilt [deg]'); title(sprintf('Start lean %.0f deg, push %.1f N at t=%.1f s -> returns to 0 deg',rad2deg(theta0),Fpush,tPush));
subplot(4,1,2); plot(x.Time, x.Data,'LineWidth',1.4); grid on; ylabel('Axle position [m]');
subplot(4,1,3); plot(ph.Time, rad2deg(ph.Data),'LineWidth',1.4); grid on; ylabel('Wheel angle [deg]');
subplot(4,1,4); plot(u.Time, u.Data,'LineWidth',1.4); grid on; ylabel('PWM'); xlabel('Time [s]');

fprintf('Final tilt = %.3f deg | axle travel = %.3f m | wheel rotation = %.1f deg\n', ...
    rad2deg(th.Data(end)), x.Data(end), rad2deg(ph.Data(end)));
% Mechanics Explorer opens automatically and shows the 3-D robot, wheels turning.

%% ------------------------------ LOCAL FUNCTIONS --------------------------
function s = mk(name,kind,cen,dims,mass,col)
    s = struct('name',name,'kind',kind,'c',cen,'d',dims,'m',mass,'col',col);
end

function addSolidBody(mdl, comp, parentPort)
% Place a solid in the tilt-joint follower frame F.
% F axes in world terms:  fx = -Z,  fy = -X,  fz = +Y
    Lb  = 'sm_lib/';
    cW  = comp.c;  tname = ['T_' comp.name];
    tr  = [mdl '/' tname];
    add_block([Lb 'Frames and Transforms/Rigid Transform'], tr);
    setp(tr,'TranslationMethod','Cartesian');
    setp(tr,'TranslationCartesianOffset',sprintf('[%g %g %g]',-cW(3),-cW(1),cW(2)));
    setp(tr,{'TranslationCartesianOffsetUnits','TranslationCartesianOffsetUnit'},'m');
    sb = [mdl '/' comp.name];
    switch comp.kind
        case 'brick'
            add_block([Lb 'Body Elements/Brick Solid'], sb);
            d = comp.d;  dF = [d(3) d(1) d(2)];            % world XYZ -> F axes
            setp(sb,{'BrickDimensions','Dimensions'},sprintf('[%g %g %g]',dF));
            setp(sb,{'BrickDimensionsUnits','DimensionsUnits'},'m');
            vol = prod(d);
        case 'cylZ'
            setp(tr,'RotationMethod','StandardAxis');       % cylinder axis z -> F x (vertical)
            setp(tr,'RotationStandardAxis','+Y');
            setp(tr,'RotationAngle','90');
            setp(tr,{'RotationAngleUnits','RotationAngleUnit'},'deg');
            add_block([Lb 'Body Elements/Cylindrical Solid'], sb);
            setp(sb,'Radius',num2str(comp.d(1)));
            setp(sb,{'RadiusUnits','RadiusUnit'},'m');
            setp(sb,'Length',num2str(comp.d(2)));
            setp(sb,{'LengthUnits','LengthUnit'},'m');
            vol = pi*comp.d(1)^2*comp.d(2);
    end
    setp(sb,'Density',num2str(comp.m/vol));
    setp(sb,{'DensityUnits','DensityUnit'},'kg/m^3');
    setp(sb,'GraphicDiffuseColor',sprintf('[%g %g %g]',comp.col));
    add_line(mdl, parentPort, [tname '/LConn1']);
    add_line(mdl, [tname '/RConn1'], pn(mdl, comp.name));
end

function setp(blk, names, val)
% Try alternative parameter names; warn if none can be set.
    if ischar(names), names = {names}; end
    for i = 1:numel(names)
        try, set_param(blk, names{i}, val); return; catch, end
    end
    warning('Could not set %s (%s) = %s. Set it manually in the block dialog.', ...
            blk, strjoin(names,'/'), val);
end

function p = pn(sys, blkName)
% Port string for a single-port physical block (works for L or R side).
    ph = get_param([sys '/' blkName],'PortHandles');
    if isfield(ph,'LConn') && ~isempty(ph.LConn)
        p = [blkName '/LConn1'];
    else
        p = [blkName '/RConn1'];
    end
end