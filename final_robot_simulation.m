
clc;
clear;
close all;

%% ==========================================
%  3 DOF ROBOTIC MANIPULATOR
%  FINAL OPTIMIZED PICK AND PLACE SIMULATION
%  MATLAB R2026a
%  ELBOW-UP CONFIGURATION
%  TARGET DURATION: 9 SECONDS
%% ==========================================

%% 1. ROBOT PARAMETERS

L1 = 0.30;
L2 = 0.25;
L3 = 0.15;
H  = 0.15;

B = L2 + L3;

cubeSize = 0.08;

%% 2. ANIMATION SETTINGS

samples = 30;

segmentDurations = [1.2 1.0 1.0 2.0 1.0 0.8 2.0];

totalDuration = sum(segmentDurations);

fprintf("TARGET ANIMATION TIME: %.2f seconds\n", ...
    totalDuration);

%% 3. HOME AND PICK/PLACE POSITIONS

qHome = [0 0 0];

homePosition = [L1+B, 0, H];

approachPick = [0.55 0.10 0.25];

pick = [0.55 0.10 0.08];

lift = [0.55 0.10 0.25];

abovePlace = [0.35 -0.25 0.25];

place = [0.35 -0.25 0.08];

retreat = abovePlace;

%% 4. WAYPOINTS

targets = [
    homePosition;
    approachPick;
    pick;
    lift;
    abovePlace;
    place;
    retreat;
    homePosition
];

%% 5. INVERSE KINEMATICS

qWaypoints = zeros(8,3);

qWaypoints(1,:) = qHome;
qWaypoints(8,:) = qHome;

for i = 2:7

    qWaypoints(i,:) = solveIK( ...
        targets(i,:),L1,B,H);

end

disp("==================================");
disp("ROBOT JOINT CONFIGURATIONS");
disp("==================================");


disp(array2table( ...
    rad2deg(qWaypoints), ...
    'VariableNames', ...
    {'Joint1','Joint2','Joint3'}));


%% 6. CHECK THAT ROBOT STAYS ABOVE FLOOR

minimumHeight = inf;

for segment = 1:7

    for j = 1:100

        s = (j-1)/99;

        h = 3*s^2-2*s^3;

        q = qWaypoints(segment,:) ...
            + h*(qWaypoints(segment+1,:) ...
            -qWaypoints(segment,:));

        P = jointPositions(q,L1,L2,L3,H);

        minimumHeight = min( ...
            minimumHeight,min(P(:,3)));

    end

end

fprintf("MINIMUM ROBOT JOINT HEIGHT: %.4f m\n", ...
    minimumHeight);

if minimumHeight < -1e-8
    error("Robot trajectory goes below the floor!");
end

%% 7. CREATE FIGURE

fig = figure( ...
    "Name","FINAL 3 DOF ROBOTIC MANIPULATOR", ...
    "Color","white", ...
    "Position",[80 50 1150 780]);

ax = axes(fig);

hold(ax,"on");

grid(ax,"on");

axis(ax,"equal");

xlim(ax,[-0.20 0.85]);
ylim(ax,[-0.50 0.50]);
zlim(ax,[0 0.75]);

xlabel(ax,"X Position (m)");
ylabel(ax,"Y Position (m)");
zlabel(ax,"Z Position (m)");

view(ax,135,25);

set(ax,"FontSize",11);

%% 8. DRAW BLACK CYLINDRICAL BASE

[Xb,Yb,Zb] = cylinder(0.09,32);

surf(ax,Xb,Yb,Zb*H, ...
    "FaceColor",[0.12 0.13 0.17], ...
    "EdgeColor","none");

%% 9. INITIAL ROBOT POSITION

P = jointPositions(qHome,L1,L2,L3,H);

%% 10. CREATE ROBOT LINKS

% Orange link

hLink(1) = createCylinderBetween( ...
    ax,P(2,:),P(3,:), ...
    0.035,[0.88 0.53 0.20]);

% Green link

hLink(2) = createCylinderBetween( ...
    ax,P(3,:),P(4,:), ...
    0.032,[0.12 0.57 0.43]);

% Blue link

hLink(3) = createCylinderBetween( ...
    ax,P(4,:),P(5,:), ...
    0.030,[0.12 0.38 0.82]);

%% 11. CREATE RED SPHERICAL JOINTS

[sx,sy,sz] = sphere(16);

jointRadius = 0.045;

hJoint = gobjects(4,1);

for k = 1:4

    c = P(k+1,:);

    hJoint(k) = surf(ax, ...
        c(1)+jointRadius*sx, ...
        c(2)+jointRadius*sy, ...
        c(3)+jointRadius*sz, ...
        "FaceColor",[0.78 0.20 0.20], ...
        "EdgeColor","none");

end

%% 12. CREATE TWO-FINGER GRIPPER

p4 = P(5,:);

openSpacing = 0.065;
closedSpacing = 0.043;

lateral = [0 1 0];

f1 = p4+openSpacing*lateral;
f2 = p4-openSpacing*lateral;

f1end = f1+[0 0 -0.07];
f2end = f2+[0 0 -0.07];

hFinger1 = createCylinderBetween( ...
    ax,f1,f1end,0.009,[0.15 0.15 0.18]);

hFinger2 = createCylinderBetween( ...
    ax,f2,f2end,0.009,[0.15 0.15 0.18]);

hBridge = createCylinderBetween( ...
    ax,f1,f2,0.009,[0.35 0.35 0.38]);

%% 13. CREATE RED CUBE

cubeCenter = [pick(1),pick(2),cubeSize/2];

cubeFaces = [
    1 2 3 4;
    5 6 7 8;
    1 2 6 5;
    2 3 7 6;
    3 4 8 7;
    4 1 5 8
];

hCube = patch(ax, ...
    "Vertices",cubeVertices(cubeCenter,cubeSize), ...
    "Faces",cubeFaces, ...
    "FaceColor",[0.90 0.12 0.10], ...
    "EdgeColor","black", ...
    "LineWidth",1.5);

%% 14. PICKUP AND DROP ZONES

a = linspace(0,2*pi,60);

plot3(ax, ...
    pick(1)+0.07*cos(a), ...
    pick(2)+0.07*sin(a), ...
    zeros(size(a))+0.003, ...
    "g--","LineWidth",1.5);

plot3(ax, ...
    place(1)+0.07*cos(a), ...
    place(2)+0.07*sin(a), ...
    zeros(size(a))+0.003, ...
    "b--","LineWidth",1.5);

text(ax,pick(1),pick(2),0.01, ...
    "PICKUP","Color","green", ...
    "FontWeight","bold");

text(ax,place(1),place(2),0.01, ...
    "DROP","Color","blue", ...
    "FontWeight","bold");

%% 15. LIGHTING

camlight(ax,"headlight");

lighting(ax,"gouraud");

material(ax,"dull");

%% 16. START ANIMATION

disp("==================================");
disp("STARTING PICK AND PLACE");
disp("==================================");

animationClock = tic;

elapsedBefore = 0;

for segment = 1:7

    qStart = qWaypoints(segment,:);

    qEnd = qWaypoints(segment+1,:);

    for j = 1:samples

        %% CUBIC INTERPOLATION

        s = (j-1)/(samples-1);

        h = 3*s^2-2*s^3;

        q = qStart+h*(qEnd-qStart);

        %% FORWARD KINEMATICS

        P = jointPositions(q,L1,L2,L3,H);

        p4 = P(5,:);

        %% GRIPPER CONTROL

        grip = 0;

        if segment == 2

            % Close gripper near the cube

            grip = smoothStep(max(0,(s-0.70)/0.30));

        elseif segment == 3 || segment == 4

            grip = 1;

        elseif segment == 5

            % Open gripper near the destination

            grip = 1-smoothStep(max(0,(s-0.70)/0.30));

        end

        fingerSpacing = openSpacing ...
            +(closedSpacing-openSpacing)*grip;

        %% CUBE POSITION

        if segment >= 3 && segment <= 5

            % Cube follows gripper

            cubeCenter = p4-[0 0 cubeSize/2];

        elseif segment <= 2

            % Cube remains at pickup

            cubeCenter = [pick(1),pick(2),cubeSize/2];

        else

            % Cube stays at destination

            cubeCenter = [place(1),place(2),cubeSize/2];

        end

        %% UPDATE ORANGE LINK

        updateCylinder(hLink(1), ...
            P(2,:),P(3,:),0.035);

        %% UPDATE GREEN LINK

        updateCylinder(hLink(2), ...
            P(3,:),P(4,:),0.032);

        %% UPDATE BLUE LINK

        updateCylinder(hLink(3), ...
            P(4,:),P(5,:),0.030);

        %% UPDATE SPHERICAL JOINTS

        for k = 1:4

            updateSphere(hJoint(k), ...
                P(k+1,:),jointRadius,sx,sy,sz);

        end

        %% UPDATE GRIPPER

        t1 = q(1);

        lateral = [-sin(t1),cos(t1),0];

        f1 = p4+fingerSpacing*lateral;

        f2 = p4-fingerSpacing*lateral;

        f1end = f1+[0 0 -0.07];

        f2end = f2+[0 0 -0.07];

        updateCylinder(hFinger1, ...
            f1,f1end,0.009);

        updateCylinder(hFinger2, ...
            f2,f2end,0.009);

        updateCylinder(hBridge, ...
            f1,f2,0.009);

        %% UPDATE CUBE

        set(hCube,"Vertices", ...
            cubeVertices(cubeCenter,cubeSize));

        %% OPERATION STATUS

        if segment == 1
            operation = "MOVING FROM HOME";

        elseif segment == 2
            operation = "APPROACHING AND GRASPING";

        elseif segment == 3
            operation = "LIFTING CUBE";

        elseif segment == 4
            operation = "TRANSPORTING CUBE";

        elseif segment == 5
            operation = "PLACING CUBE";

        elseif segment == 6
            operation = "RETREATING";

        else
            operation = "RETURNING HOME";

        end

        %% LIVE JOINT INFORMATION

        title(ax,{ ...
            "3 DOF ROBOTIC MANIPULATOR", ...
            sprintf("%s | J1: %.1f deg | J2: %.1f deg | J3: %.1f deg", ...
            operation, ...
            rad2deg(q(1)), ...
            rad2deg(q(2)), ...
            rad2deg(q(3)))});

        %% MAINTAIN TIMING

        targetTime = elapsedBefore ...
            +(j-1)/(samples-1)*segmentDurations(segment);

        drawnow limitrate;

        remaining = targetTime-toc(animationClock);

        if remaining > 0
            pause(remaining);
        end

    end

    elapsedBefore = elapsedBefore+segmentDurations(segment);

end

%% 17. FINAL RESULT

actualTime = toc(animationClock);

title(ax, ...
    "3 DOF ROBOT - PICK AND PLACE COMPLETED");

disp("==================================");
disp("PICK AND PLACE COMPLETED!");
disp("CUBE PLACED SUCCESSFULLY!");
disp("ROBOT RETURNED TO HOME!");
fprintf("TARGET DURATION: %.2f seconds\n",totalDuration);
fprintf("ACTUAL DURATION: %.2f seconds\n",actualTime);
disp("==================================");

%% ==========================================
% LOCAL FUNCTIONS
%% ==========================================

function q = solveIK(target,L1,B,H)

    x = target(1);
    y = target(2);
    z = target(3);

    % Base rotation

    theta1 = atan2(y,x);

    % Planar distance

    r = sqrt(x^2+y^2);

    zr = z-H;

    % Inverse kinematics

    c3 = (r^2+zr^2-L1^2-B^2)/(2*L1*B);

    if abs(c3)>1+1e-10
        error("Target outside robot workspace!");
    end

    c3 = max(-1,min(1,c3));

    % ELBOW-UP CONFIGURATION

    theta3 = -acos(c3);

    theta2 = atan2(zr,r) ...
        -atan2(B*sin(theta3), ...
        L1+B*cos(theta3));

    q = [theta1 theta2 theta3];

end

function P = jointPositions(q,L1,L2,L3,H)

    t1 = q(1);
    t2 = q(2);
    t3 = q(3);

    p0 = [0 0 0];

    p1 = [0 0 H];

    p2 = [
        L1*cos(t1)*cos(t2), ...
        L1*sin(t1)*cos(t2), ...
        H+L1*sin(t2)
    ];

    p3 = [
        p2(1)+L2*cos(t1)*cos(t2+t3), ...
        p2(2)+L2*sin(t1)*cos(t2+t3), ...
        p2(3)+L2*sin(t2+t3)
    ];

    p4 = [
        p3(1)+L3*cos(t1)*cos(t2+t3), ...
        p3(2)+L3*sin(t1)*cos(t2+t3), ...
        p3(3)+L3*sin(t2+t3)
    ];

    P = [p0;p1;p2;p3;p4];

end

function h = createCylinderBetween(ax,p1,p2,radius,color)

    [X,Y,Z] = cylinderData(p1,p2,radius);

    h = surf(ax,X,Y,Z, ...
        "FaceColor",color, ...
        "EdgeColor","none");

end

function updateCylinder(h,p1,p2,radius)

    [X,Y,Z] = cylinderData(p1,p2,radius);

    set(h, ...
        "XData",X, ...
        "YData",Y, ...
        "ZData",Z);

end

function [X,Y,Z] = cylinderData(p1,p2,radius)

    v = p2-p1;

    len = norm(v);

    if len < 1e-10
        len = 1e-10;
    end

    v = v/len;

    ref = [0 0 1];

    if abs(dot(v,ref))>0.95
        ref = [0 1 0];
    end

    u = cross(v,ref);

    u = u/norm(u);

    w = cross(v,u);

    [xc,yc,zc] = cylinder(radius,24);

    zc = zc*len;

    X = p1(1)+u(1)*xc+w(1)*yc+v(1)*zc;

    Y = p1(2)+u(2)*xc+w(2)*yc+v(2)*zc;

    Z = p1(3)+u(3)*xc+w(3)*yc+v(3)*zc;

end

function updateSphere(h,c,r,sx,sy,sz)

    set(h, ...
        "XData",c(1)+r*sx, ...
        "YData",c(2)+r*sy, ...
        "ZData",c(3)+r*sz);

end

function V = cubeVertices(center,side)

    h = side/2;

    V = [
        -h -h -h;
         h -h -h;
         h  h -h;
        -h  h -h;
        -h -h  h;
         h -h  h;
         h  h  h;
        -h  h  h
    ];

    V = V+center;

end

function y = smoothStep(x)

    x = max(0,min(1,x));

    y = 3*x^2-2*x^3;

end
