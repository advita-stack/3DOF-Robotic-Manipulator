
clc;
clear;
close all;

%% =========================================================
%  DESIGN, MODELLING AND SIMULATION OF A 3-DOF ROBOTIC ARM
%
%  1. D-H Modelling
%  2. Forward Kinematics
%  3. Inverse Kinematics
%  4. Cubic Trajectory Planning
%  5. Autonomous Pick and Place
%  6. 3D Robot Animation
%  7. Position Accuracy Verification
%  8. Joint Position, Velocity and Acceleration Graphs
%% =========================================================

%% 1. ROBOT PARAMETERS

L1 = 0.30;       % First arm link (m)
L2 = 0.25;       % Second arm link (m)
L3 = 0.15;       % End-effector extension (m)
H  = 0.15;       % Shoulder height (m)

cubeSize = 0.05;

positionTolerance = 1;   % Accuracy requirement in mm

fprintf('\n============================================\n');
fprintf('       3-DOF ROBOTIC MANIPULATOR\n');
fprintf('============================================\n');

fprintf('\nRobot dimensions:\n');
fprintf('L1 = %.2f m\n',L1);
fprintf('L2 = %.2f m\n',L2);
fprintf('L3 = %.2f m\n',L3);
fprintf('H  = %.2f m\n',H);

%% 2. DENAVIT-HARTENBERG PARAMETERS

% Standard D-H convention:
% A = RotZ(theta)*TransZ(d)*TransX(a)*RotX(alpha)
%
% Joint    theta     d      a       alpha
%   1       q1       H      0       pi/2
%   2       q2       0      L1      0
%   3       q3       0      L2      0
%
% Tool extension = L3

DH = [
    0 H  0  pi/2;
    0 0  L1 0;
    0 0  L2 0
];

fprintf('\nD-H Parameter Table:\n');

disp(array2table(DH, ...
    'VariableNames',{'Theta','d','a','Alpha'}));

%% 3. HOME POSITION

% All three joints at zero angle

qHome = [0 0 0];

homeTarget = forwardKinematics(qHome,DH,L3);

fprintf('\nHome position:\n');
fprintf('X = %.4f m\n',homeTarget(1));
fprintf('Y = %.4f m\n',homeTarget(2));
fprintf('Z = %.4f m\n',homeTarget(3));

%% 4. PICK AND PLACE TARGETS

% Home -> Approach Pick -> Pick -> Lift
% -> Above Place -> Place -> Retreat -> Home

approachPick = [0.55  0.10 0.25];

pickPosition = [0.55  0.10 0.08];

liftPosition = [0.55  0.10 0.25];

abovePlace = [0.35 -0.25 0.25];

placePosition = [0.35 -0.25 0.08];

retreatPosition = [0.35 -0.25 0.25];

targets = [
    homeTarget;
    approachPick;
    pickPosition;
    liftPosition;
    abovePlace;
    placePosition;
    retreatPosition;
    homeTarget
];

targetNames = {
    'Home';
    'Approach Pick';
    'Pick';
    'Lift';
    'Above Place';
    'Place';
    'Retreat';
    'Return Home'
};

%% 5. ANALYTICAL INVERSE KINEMATICS

% The effective second link is L2 + L3.
% The negative elbow angle selects the configuration
% that keeps the elbow above the ground for these targets.

jointTargets = zeros(size(targets,1),3);

fprintf('\n============================================\n');
fprintf('         INVERSE KINEMATICS\n');
fprintf('============================================\n');

for k = 1:size(targets,1)

    % Explicitly preserve the exact home configuration
    % at the beginning and end of the sequence.

    if k == 1 || k == size(targets,1)

        qSolution = qHome;

    else

        qSolution = solveIK( ...
            targets(k,:),H,L1,L2,L3);

    end

    jointTargets(k,:) = qSolution;

    calculatedPosition = forwardKinematics( ...
        qSolution,DH,L3);

    errorMM = norm(calculatedPosition-targets(k,:))*1000;

    fprintf('\n%s:\n',targetNames{k});

    fprintf('Desired position:    %.4f %.4f %.4f m\n', ...
        targets(k,1),targets(k,2),targets(k,3));

    fprintf('Calculated position: %.4f %.4f %.4f m\n', ...
        calculatedPosition(1), ...
        calculatedPosition(2), ...
        calculatedPosition(3));

    fprintf('Position error: %.6f mm\n',errorMM);

    if errorMM > positionTolerance
        error('Position accuracy requirement not satisfied.');
    end
end

fprintf('\nAll target positions passed the 1 mm accuracy check.\n');

%% 6. FORWARD KINEMATICS VERIFICATION

fprintf('\n============================================\n');
fprintf('        FORWARD KINEMATICS\n');
fprintf('============================================\n');

for k = 1:size(jointTargets,1)

    p = forwardKinematics(jointTargets(k,:),DH,L3);

    fprintf('%s: X=%.4f, Y=%.4f, Z=%.4f m\n', ...
        targetNames{k},p(1),p(2),p(3));
end

%% 7. HOMOGENEOUS TRANSFORMATION MATRIX

T = transformationMatrix(qHome,DH,L3);

fprintf('\nTransformation matrix at home:\n');
disp(T);

%% 8. TRAJECTORY SETTINGS

% Total planned duration = 9 seconds

segmentDuration = [1.5 1.0 1.0 1.5 1.0 1.0 2.0];

samplesPerSegment = 60;

totalTime = [];
allAngles = [];
allVelocity = [];
allAcceleration = [];

timeOffset = 0;

%% 9. CREATE 3D SIMULATION ENVIRONMENT

figure('Name','3-DOF Robot Simulation', ...
    'Color','w','Position',[80 80 1100 750]);

ax = axes;

hold(ax,'on');
grid(ax,'on');
axis(ax,'equal');

xlabel('X (m)');
ylabel('Y (m)');
zlabel('Z (m)');

title('Autonomous 3-DOF Robotic Manipulator');

xlim([-0.15 0.85]);
ylim([-0.55 0.55]);
zlim([0 0.75]);

view(45,25);

% Ground plane

[Xg,Yg] = meshgrid(-0.2:0.1:0.9,-0.6:0.1:0.6);

surf(Xg,Yg,zeros(size(Xg)), ...
    'FaceColor',[0.88 0.88 0.88], ...
    'EdgeColor',[0.75 0.75 0.75]);

% Black cylindrical base

[bx,by,bz] = cylinder(0.10,40);

bz = bz*0.06;

surf(bx,by,bz, ...
    'FaceColor',[0.08 0.08 0.08], ...
    'EdgeColor','none');

%% 10. CREATE CUBE

cubeInitialPosition = [
    pickPosition(1), ...
    pickPosition(2), ...
    cubeSize/2
];

cubeHandle = drawCube(cubeInitialPosition,cubeSize);

% Pick marker

plot3(pickPosition(1),pickPosition(2),0.01, ...
    'go','MarkerFaceColor','g','MarkerSize',10);

% Place marker

plot3(placePosition(1),placePosition(2),0.01, ...
    'mo','MarkerFaceColor','m','MarkerSize',10);

text(pickPosition(1),pickPosition(2),0.04,' PICK');
text(placePosition(1),placePosition(2),0.04,' PLACE');

%% 11. INITIAL ROBOT GRAPHICS

q = jointTargets(1,:);

[P0,P1,P2,P3] = robotPoints(q,DH,L3);

% Orange first link

link1 = plot3([P0(1) P1(1)], ...
    [P0(2) P1(2)], ...
    [P0(3) P1(3)], ...
    'Color',[1 0.45 0.05], ...
    'LineWidth',10);

% Green second link

link2 = plot3([P1(1) P2(1)], ...
    [P1(2) P2(2)], ...
    [P1(3) P2(3)], ...
    'Color',[0.1 0.7 0.2], ...
    'LineWidth',9);

% Blue third link

link3 = plot3([P2(1) P3(1)], ...
    [P2(2) P3(2)], ...
    [P2(3) P3(3)], ...
    'Color',[0.1 0.35 1], ...
    'LineWidth',8);

% Red spherical joints

joints = scatter3( ...
    [P0(1) P1(1) P2(1) P3(1)], ...
    [P0(2) P1(2) P2(2) P3(2)], ...
    [P0(3) P1(3) P2(3) P3(3)], ...
    120,'r','filled');

% Two-finger gripper

[finger1,finger2] = drawGripper(P3,q,0.04);

%% 12. AUTONOMOUS PICK AND PLACE ANIMATION

fprintf('\n============================================\n');
fprintf('       SIMULATION STARTED\n');
fprintf('============================================\n');

for segment = 1:size(jointTargets,1)-1

    qStart = jointTargets(segment,:);
    qEnd = jointTargets(segment+1,:);

    duration = segmentDuration(segment);

    t = linspace(0,duration,samplesPerSegment);

    s = t/duration;

    % Cubic trajectory equation:
    % q(t) = q0 + (qf-q0)*(3s^2 - 2s^3)

    blend = 3*s.^2 - 2*s.^3;

    qTrajectory = zeros(samplesPerSegment,3);

    velocity = zeros(samplesPerSegment,3);

    acceleration = zeros(samplesPerSegment,3);

    for j = 1:3

        delta = qEnd(j)-qStart(j);

        qTrajectory(:,j) = ...
            qStart(j)+delta*blend';

        velocity(:,j) = ...
            delta*(6*s.*(1-s)/duration)';

        acceleration(:,j) = ...
            delta*(6-12*s)'/(duration^2);
    end

    % Save trajectory data without duplicate samples

    if segment == 1
        firstSample = 1;
    else
        firstSample = 2;
    end

    totalTime = [totalTime; ...
        (timeOffset+t(firstSample:end))'];

    allAngles = [allAngles; ...
        qTrajectory(firstSample:end,:)];

    allVelocity = [allVelocity; ...
        velocity(firstSample:end,:)];

    allAcceleration = [allAcceleration; ...
        acceleration(firstSample:end,:)];

    %% ANIMATION LOOP

    for n = 1:samplesPerSegment

        q = qTrajectory(n,:);

        [A,B,C,D] = robotPoints(q,DH,L3);

        % Ground clearance check

        minHeight = min([A(3),B(3),C(3),D(3)]);

        if minHeight < -1e-8
            error('Robot moved below the ground plane.');
        end

        % Update first link

        set(link1, ...
            'XData',[A(1) B(1)], ...
            'YData',[A(2) B(2)], ...
            'ZData',[A(3) B(3)]);

        % Update second link

        set(link2, ...
            'XData',[B(1) C(1)], ...
            'YData',[B(2) C(2)], ...
            'ZData',[B(3) C(3)]);

        % Update third link

        set(link3, ...
            'XData',[C(1) D(1)], ...
            'YData',[C(2) D(2)], ...
            'ZData',[C(3) D(3)]);

        % Update joints

        set(joints, ...
            'XData',[A(1) B(1) C(1) D(1)], ...
            'YData',[A(2) B(2) C(2) D(2)], ...
            'ZData',[A(3) B(3) C(3) D(3)]);

        %% GRIPPER OPERATION

        if segment <= 2

            opening = 0.04;       % Gripper open

        elseif segment <= 5

            opening = 0.012;      % Gripper closed

        else

            opening = 0.04;       % Gripper open

        end

        updateGripper(finger1,finger2,D,q,opening);

        %% CUBE MOVEMENT

        % Segment 3: lift cube
        % Segment 4: transport cube
        % Segment 5: lower cube at placement position
        % Segment 6: release cube

        if segment >= 3 && segment <= 5

            cubeCenter = D-[0 0 0.055];

            updateCube(cubeHandle,cubeCenter,cubeSize);

        elseif segment >= 6

            updateCube(cubeHandle, ...
                [placePosition(1), ...
                 placePosition(2), ...
                 cubeSize/2],cubeSize);
        end

        drawnow;

        pause(0.01);

    end

    timeOffset = timeOffset+duration;

    fprintf('%s completed.\n',targetNames{segment+1});

end

%% 13. FINAL CUBE POSITION

finalCubePosition = [
    placePosition(1), ...
    placePosition(2), ...
    cubeSize/2
];

updateCube(cubeHandle,finalCubePosition,cubeSize);

fprintf('\nPICK AND PLACE COMPLETED!\n');
fprintf('CUBE PLACED SUCCESSFULLY!\n');
fprintf('ROBOT RETURNED TO HOME!\n');

fprintf('\nTarget duration: 9.00 seconds\n');
fprintf('Planned trajectory duration: %.2f seconds\n', ...
    sum(segmentDuration));

%% 14. JOINT POSITION GRAPH

figure('Name','Joint Position Analysis','Color','w');

plot(totalTime,rad2deg(allAngles),'LineWidth',1.6);

grid on;

xlabel('Time (s)');
ylabel('Angle (degrees)');

title('Joint Position Trajectories');

legend('Joint 1','Joint 2','Joint 3','Location','best');

%% 15. JOINT VELOCITY GRAPH

figure('Name','Joint Velocity Analysis','Color','w');

plot(totalTime,rad2deg(allVelocity),'LineWidth',1.6);

grid on;

xlabel('Time (s)');
ylabel('Velocity (degrees/s)');

title('Joint Velocity Profiles');

legend('Joint 1','Joint 2','Joint 3','Location','best');

%% 16. JOINT ACCELERATION GRAPH

figure('Name','Joint Acceleration Analysis','Color','w');

plot(totalTime,rad2deg(allAcceleration),'LineWidth',1.6);

grid on;

xlabel('Time (s)');
ylabel('Acceleration (degrees/s^2)');

title('Joint Acceleration Profiles');

legend('Joint 1','Joint 2','Joint 3','Location','best');

%% 17. FINAL ACCURACY REPORT

fprintf('\n============================================\n');
fprintf('          FINAL ACCURACY REPORT\n');
fprintf('============================================\n');

maxError = 0;

for k = 1:size(targets,1)

    calculated = forwardKinematics( ...
        jointTargets(k,:),DH,L3);

    err = norm(calculated-targets(k,:))*1000;

    maxError = max(maxError,err);

    fprintf('%s error = %.6f mm\n',targetNames{k},err);

end

fprintf('\nMaximum end-effector error = %.6f mm\n',maxError);

if maxError <= positionTolerance

    fprintf('ACCURACY REQUIREMENT: PASSED\n');

else

    fprintf('ACCURACY REQUIREMENT: NOT PASSED\n');

end

%% 18. PROJECT SUMMARY

fprintf('\n============================================\n');
fprintf('             PROJECT SUMMARY\n');
fprintf('============================================\n');

fprintf('Degrees of freedom       : 3\n');
fprintf('D-H modelling            : Completed\n');
fprintf('Forward kinematics       : Completed\n');
fprintf('Inverse kinematics       : Completed\n');
fprintf('Cubic trajectory         : Completed\n');
fprintf('Pick and place           : Completed\n');
fprintf('Return to home           : Completed\n');
fprintf('Position accuracy check  : Completed\n');
fprintf('Trajectory graphs        : Generated\n');

fprintf('\nSIMULATION FINISHED!\n');

%% =========================================================
%                  LOCAL FUNCTIONS
%% =========================================================

function A = dhMatrix(theta,d,a,alpha)

    A = [
        cos(theta), -sin(theta)*cos(alpha), ...
        sin(theta)*sin(alpha), a*cos(theta);

        sin(theta), cos(theta)*cos(alpha), ...
        -cos(theta)*sin(alpha), a*sin(theta);

        0, sin(alpha), cos(alpha), d;

        0, 0, 0, 1
    ];

end

function T = transformationMatrix(q,DH,L3)

    T = eye(4);

    for i = 1:3

        theta = q(i)+DH(i,1);

        d = DH(i,2);

        a = DH(i,3);

        alpha = DH(i,4);

        A = dhMatrix(theta,d,a,alpha);

        T = T*A;

    end

    % Fixed tool extension

    Tool = [
        1 0 0 L3;
        0 1 0 0;
        0 0 1 0;
        0 0 0 1
    ];

    T = T*Tool;

end

function position = forwardKinematics(q,DH,L3)

    T = transformationMatrix(q,DH,L3);

    position = T(1:3,4)';

end

function q = solveIK(target,H,L1,L2,L3)

    % Analytical inverse kinematics
    %
    % Effective second link = L2 + L3
    %
    % q1 = base rotation
    % q2 = shoulder angle
    % q3 = elbow angle

    x = target(1);

    y = target(2);

    z = target(3);

    r = sqrt(x^2+y^2);

    dz = z-H;

    B = L2+L3;

    c3 = (r^2+dz^2-L1^2-B^2)/(2*L1*B);

    if abs(c3)>1

        error('Target is outside the robot workspace.');

    end

    % Protect against small floating-point errors

    c3 = max(-1,min(1,c3));

    % Elbow configuration selected to keep the arm
    % above the ground for the chosen target positions.

    q3 = -acos(c3);

    q2 = atan2(dz,r) - ...
        atan2(B*sin(q3),L1+B*cos(q3));

    q1 = atan2(y,x);

    q = [q1 q2 q3];

end

function [P0,P1,P2,P3] = robotPoints(q,DH,L3)

    P0 = [0 0 0];

    T = eye(4);

    % First transformation

    A1 = dhMatrix( ...
        q(1)+DH(1,1), ...
        DH(1,2), ...
        DH(1,3), ...
        DH(1,4));

    T = T*A1;

    P1 = T(1:3,4)';

    % Second transformation

    A2 = dhMatrix( ...
        q(2)+DH(2,1), ...
        DH(2,2), ...
        DH(2,3), ...
        DH(2,4));

    T = T*A2;

    P2 = T(1:3,4)';

    % Third transformation

    A3 = dhMatrix( ...
        q(3)+DH(3,1), ...
        DH(3,2), ...
        DH(3,3), ...
        DH(3,4));

    T = T*A3;

    % Tool extension

    Tool = [
        1 0 0 L3;
        0 1 0 0;
        0 0 1 0;
        0 0 0 1
    ];

    T = T*Tool;

    P3 = T(1:3,4)';

end

function h = drawCube(center,side)

    [V,F] = cubeGeometry(center,side);

    h = patch( ...
        'Vertices',V, ...
        'Faces',F, ...
        'FaceColor',[0.9 0.1 0.1], ...
        'EdgeColor','k', ...
        'LineWidth',1.2);

end

function updateCube(h,center,side)

    [V,~] = cubeGeometry(center,side);

    set(h,'Vertices',V);

end

function [V,F] = cubeGeometry(center,side)

    a = side/2;

    V = [
        -a -a -a;
         a -a -a;
         a  a -a;
        -a  a -a;
        -a -a  a;
         a -a  a;
         a  a  a;
        -a  a  a
    ];

    V = V+center;

    F = [
        1 2 3 4;
        5 6 7 8;
        1 2 6 5;
        2 3 7 6;
        3 4 8 7;
        4 1 5 8
    ];

end

function [f1,f2] = drawGripper(P,q,opening)

    [p1,p2] = gripperPoints(P,q,opening);

    f1 = plot3( ...
        [P(1) p1(1)], ...
        [P(2) p1(2)], ...
        [P(3) p1(3)], ...
        'k','LineWidth',5);

    f2 = plot3( ...
        [P(1) p2(1)], ...
        [P(2) p2(2)], ...
        [P(3) p2(3)], ...
        'k','LineWidth',5);

end

function updateGripper(f1,f2,P,q,opening)

    [p1,p2] = gripperPoints(P,q,opening);

    set(f1, ...
        'XData',[P(1) p1(1)], ...
        'YData',[P(2) p1(2)], ...
        'ZData',[P(3) p1(3)]);

    set(f2, ...
        'XData',[P(1) p2(1)], ...
        'YData',[P(2) p2(2)], ...
        'ZData',[P(3) p2(3)]);

end

function [p1,p2] = gripperPoints(P,q,opening)

    q1 = q(1);

    sideVector = [-sin(q1),cos(q1),0];

    p1 = P+opening*sideVector+[0 0 -0.05];

    p2 = P-opening*sideVector+[0 0 -0.05];

end
