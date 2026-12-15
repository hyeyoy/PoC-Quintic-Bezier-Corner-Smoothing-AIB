
%% Part 1 ARTICLE : BEZIER QUINTIC CURVE
clear; clc; close all;

set(groot,'defaultTextInterpreter','latex')
set(groot,'defaultAxesTickLabelInterpreter','latex')
set(groot,'defaultLegendInterpreter','latex')
% Step 1 : Initial CNC trajectory

% Three points defining the initial sharp corner
Pstart = [0, 0];
Ptrans = [1, 1];
Pend = [2, 0];

% Transition length and geometric parameters
L_T = 1/2 * norm(Ptrans - Pstart);
c = 1/4 * L_T;
d = 1/2 * L_T;

% Step 2 : Tangent unit vectors (Equation 5)

% Tangent vector of the first segment
ts = (Ptrans - Pstart) / norm(Ptrans - Pstart);

% Tangent vector of the second segment
te = (Pend - Ptrans) / norm(Pend - Ptrans);

% Step 3 : Six control points (Equations 4-9)

% Starting and ending points of the Bezier curve
P0 = Ptrans - (2*c + d)*ts;
P5 = Ptrans + (2*c + d)*te;

% Intermediate control points
P1 = P0 + c*ts;
P4 = P5 - c*te;

P2 = P0 + 2*c*ts;
P3 = P5 - 2*c*te;

% Step 4 : Parameter u

u = linspace(0, 1, 100);

% Step 5 : Quintic Bezier curve (Equation 1)

% X coordinates
x = (1-u).^5 * P0(1) ...
    + 5*u.*(1-u).^4 * P1(1) ...
    + 10*u.^2.*(1-u).^3 * P2(1) ...
    + 10*u.^3.*(1-u).^2 * P3(1) ...
    + 5*u.^4.*(1-u) * P4(1) ...
    + u.^5 * P5(1);

% Y coordinates
y = (1-u).^5 * P0(2) ...
    + 5*u.*(1-u).^4 * P1(2) ...
    + 10*u.^2.*(1-u).^3 * P2(2) ...
    + 10*u.^3.*(1-u).^2 * P3(2) ...
    + 5*u.^4.*(1-u) * P4(2) ...
    + u.^5 * P5(2);

% Step 6 : Plot the trajectories

% Initial trajectory
X = [Pstart(1), Ptrans(1), Pend(1)];
Y = [Pstart(2), Ptrans(2), Pend(2)];

% Control polygon
Px = [P0(1), P1(1), P2(1), P3(1), P4(1), P5(1)];
Py = [P0(2), P1(2), P2(2), P3(2), P4(2), P5(2)];

% Colors
turquoise   = [0.00 0.60 0.80];
darkGray    = [0.25 0.25 0.25];
controlGray = [0.50 0.50 0.50];
orangePoint = [0.85 0.33 0.10];

figure;
hold on;
grid on;
axis equal;
box on;

% Original sharp corner
plot(X,Y,'--', ...
    'Color',darkGray, ...
    'LineWidth',1.5)

% Control polygon
plot(Px,Py,'o--', ...
    'Color',controlGray, ...
    'MarkerFaceColor',controlGray, ...
    'MarkerEdgeColor',controlGray, ...
    'MarkerSize',5, ...
    'LineWidth',1)

% Quintic Bezier curve
plot(x,y,'-', ...
    'Color',turquoise, ...
    'LineWidth',3)

% Transition point
plot(Ptrans(1),Ptrans(2), ...
    'o', ...
    'MarkerSize',7, ...
    'MarkerFaceColor',orangePoint, ...
    'MarkerEdgeColor','k')

% Control point labels
text(P0(1)-0.06,P0(2)-0.02,'$P_0$')

text(P1(1)-0.02,P1(2)+0.03,'$P_1$')

text(P2(1)-0.02,P2(2)+0.04,'$P_2$')

text(P3(1)+0.02,P3(2)+0.04,'$P_3$')

text(P4(1)+0.03,P4(2)+0.02,'$P_4$')

text(P5(1)+0.04,P5(2)-0.02,'$P_5$')

text(Ptrans(1)+0.03,Ptrans(2)+0.03,'$P_{trans}$')

legend({'Initial trajectory', ...
        'Control polygon', ...
        'Quintic Bezier curve', ...
        'Transition point'}, ...
        'Interpreter','latex', ...
        'Location','best')

xlabel('$x$','Interpreter','latex')
ylabel('$y$','Interpreter','latex')

title('Quintic Bezier Corner Smoothing', ...
      'Interpreter','latex')

set(gca,...
    'FontSize',11,...
    'FontName','Times New Roman',...
    'LineWidth',1)
%% The effect of changing c/d (control of the position of control points) such c and d are the euclidian distances
%for a cornering angle of 60 deg when P0 and P5 are fixed

clear; clc; close all;
set(groot,'defaultTextInterpreter','latex')
set(groot,'defaultAxesTickLabelInterpreter','latex')
set(groot,'defaultLegendInterpreter','latex')

% Step 1 : Initial parameters

theta = deg2rad(60);   % Corner angle = 60 degrees
LT = 1;                % Fixed transition length (Equation 18)

% Three ratios used in Figure 3
n_values = [0.2 0.6 0.9];

% Symmetric corner geometry
Ptrans = [0 0];
Pstart = [-sin(theta/2), -cos(theta/2)];
Pend = [sin(theta/2), -cos(theta/2)];

% Unit tangent vectors (Equation 5)
ts = (Ptrans-Pstart)/norm(Ptrans-Pstart);
te = (Pend-Ptrans)/norm(Pend-Ptrans);

% Bezier parameter
u = linspace(0,1,500);

% Step 2 : Calculate the three Bezier curves

figure;

for k = 1:length(n_values)

    % Current ratio
    n = n_values(k);

    % Calculate c and d while keeping LT = 1
    d = LT/(2*n+1);
    c = n*d;

    % Six control points (Equation 9)
    P0 = Ptrans - (2*c+d)*ts;
    P5 = Ptrans + (2*c+d)*te;

    P1 = P0 + c*ts;
    P2 = P0 + 2*c*ts;

    P4 = P5 - c*te;
    P3 = P5 - 2*c*te;

    % Step 3 : Quintic Bezier curve (Equation 1)

    % X coordinates
    Bx = (1-u).^5*P0(1) ...
       + 5*u.*(1-u).^4*P1(1) ...
       + 10*u.^2.*(1-u).^3*P2(1) ...
       + 10*u.^3.*(1-u).^2*P3(1) ...
       + 5*u.^4.*(1-u)*P4(1) ...
       + u.^5*P5(1);

    % Y coordinates
    By = (1-u).^5*P0(2) ...
       + 5*u.*(1-u).^4*P1(2) ...
       + 10*u.^2.*(1-u).^3*P2(2) ...
       + 10*u.^3.*(1-u).^2*P3(2) ...
       + 5*u.^4.*(1-u)*P4(2) ...
       + u.^5*P5(2);

    % Step 4 : Plot Figure 3(a)

    subplot(1,3,k)
hold on
grid on
axis equal

% Colors
turquoise    = [0.00 0.60 0.80];
darkGray     = [0.30 0.30 0.30];
controlGray  = [0.50 0.50 0.50];
orangePoint  = [0.85 0.33 0.10];

% Original sharp corner
plot([P0(1) Ptrans(1) P5(1)], ...
     [P0(2) Ptrans(2) P5(2)], ... 
     '--', ...
     'Color',darkGray, ...
     'LineWidth',1.2)

% Control polygon
Px = [P0(1) P1(1) P2(1) P3(1) P4(1) P5(1)];
Py = [P0(2) P1(2) P2(2) P3(2) P4(2) P5(2)];

plot(Px,Py,'o--', ...
     'Color',controlGray, ...
     'MarkerFaceColor',controlGray, ...
     'MarkerEdgeColor',controlGray, ...
     'MarkerSize',5, ...
     'LineWidth',1)

% Quintic Bezier curve
plot(Bx,By,'-', ...
     'Color',turquoise, ...
     'LineWidth',3)

% Original corner point
plot(Ptrans(1),Ptrans(2), ...
     'o', ...
     'MarkerFaceColor',orangePoint, ...
     'MarkerEdgeColor','k', ...
     'MarkerSize',7)

% Control-point labels (optional)
text(P0(1)-0.03,P0(2),'$P_0$', ...
    'Interpreter','latex')

text(P5(1)+0.02,P5(2),'$P_5$', ...
    'Interpreter','latex')

% Titles and labels
title(['$n = ' num2str(n) '$'], ...
      'Interpreter','latex', ...
      'FontSize',13)

xlabel('$x$','Interpreter','latex')
ylabel('$y$','Interpreter','latex')

set(gca,...
    'FontSize',11,...
    'FontName','Times New Roman',...
    'LineWidth',1)

xlim([-0.7 0.7])
ylim([-1.1 0.1])

box on

end

sgtitle('Effect of Control Point Ratio on Bezier Shape')

%% Figure 3(b) : Effect of n on Bezier Curvature

clear; clc; close all;

set(groot,'defaultTextInterpreter','latex')
set(groot,'defaultAxesTickLabelInterpreter','latex')
set(groot,'defaultLegendInterpreter','latex')

% Parameters

theta = deg2rad(60);
LT = 1;

n_values = [0.2 0.6 0.9];

Ptrans = [0 0];
Pstart = [-sin(theta/2), -cos(theta/2)];
Pend   = [ sin(theta/2), -cos(theta/2)];

ts = (Ptrans-Pstart)/norm(Ptrans-Pstart);
te = (Pend-Ptrans)/norm(Pend-Ptrans);

u = linspace(0,1,500);

% Plot

figure
hold on
grid on
box on

colors = [
    0.00 0.18 0.45 ;   % Navy blue
    0.00 0.45 0.74 ;   % Medium blue
    0.30 0.75 0.93     % Light blue
];

for k = 1:length(n_values)

    n = n_values(k);

    % Compute c and d

    d = LT/(2*n+1);
    c = n*d;

    % Control points (Equation 9)

    P0 = Ptrans - (2*c+d)*ts;
    P5 = Ptrans + (2*c+d)*te;

    P1 = P0 + c*ts;
    P2 = P0 + 2*c*ts;

    P4 = P5 - c*te;
    P3 = P5 - 2*c*te;

    % Quintic Bezier curve (Equation 1)

    Bx = (1-u).^5*P0(1) ...
       + 5*u.*(1-u).^4*P1(1) ...
       + 10*u.^2.*(1-u).^3*P2(1) ...
       + 10*u.^3.*(1-u).^2*P3(1) ...
       + 5*u.^4.*(1-u)*P4(1) ...
       + u.^5*P5(1);

    By = (1-u).^5*P0(2) ...
       + 5*u.*(1-u).^4*P1(2) ...
       + 10*u.^2.*(1-u).^3*P2(2) ...
       + 10*u.^3.*(1-u).^2*P3(2) ...
       + 5*u.^4.*(1-u)*P4(2) ...
       + u.^5*P5(2);

    % Analytical curvature - Equations 17 and 47
    % Coefficients corrected for consistency with Eq. 9

    ct = cos(theta);

    % Polynomial coefficients

    a1 = (1-ct)*(72-72*n+18*n^2);

    a2 = 288*(ct-1) + 288*n*(1-ct) ...
       - 72*n^2*(1-ct);

    a3 = 432*(1-ct) + 432*n*(ct-1) ...
       + n^2*(116-100*ct);

    a4 = 288*(ct-1) + 288*n*(1-ct) ...
       + 48*n^2*(ct-2);

    a5 = 72*(1-ct) - 60*n*(1-ct) ...
       + 6*n^2*(5+ct);

    a6 = 24*n*(ct-1) + 8*n^2*(2-ct);

    a7 = 12*n*(1-ct) - 12*n^2;

    % Polynomial A(u)

    A = a1*u.^8 ...
      + a2*u.^7 ...
      + a3*u.^6 ...
      + a4*u.^5 ...
      + a5*u.^4 ...
      + a6*u.^3 ...
      + a7*u.^2 ...
      + n^2;

    % Polynomial in the curvature numerator

    F = n*u - 2*u ...
      - 2*n*u.^3 + n*u.^4 ...
      + 4*u.^3 - 2*u.^4 + 1;

    % Curvature - analytical expression
    % Corrected normalization consistent with Eq. 9

    kappa = abs(-12*n*u.*sin(theta)*(2*n+1) ...
          .*(u-1).*F) ...
          ./ (5*LT*A.^(3/2));

    % Plot curvature distribution

    plot(u,kappa, ...
        'Color',colors(k,:), ...
        'LineWidth',2.8)

    % Maximum curvature

    fprintf('n = %.1f : Maximum curvature = %.4f\n', ...
            n,max(kappa))

end

% Formatting

xlabel('Bezier Parameter ($u$)')
ylabel('Curvature ($\kappa$)')

title('Effect of $n=c/d$ on the Curvature Distribution')

legend({'$n=0.2$', ...
        '$n=0.6$', ...
        '$n=0.9$'}, ...
        'Location','north', ...
        'Interpreter','latex')

set(gca, ...
    'FontSize',12, ...
    'FontName','Times New Roman', ...
    'LineWidth',1.2)

xlim([0 1])


%% Figure 4 : Maximum Curvature Optimization
clear; clc; close all;

set(groot,'defaultTextInterpreter','latex')
set(groot,'defaultAxesTickLabelInterpreter','latex')
set(groot,'defaultLegendInterpreter','latex')

% Step 1 : Parameters

LT = 1;

theta_values = [40 60 80 120];
n_values = linspace(0.1,2,200);
u = linspace(0,1,500);

% Scientific blue palette
colors = [
    0.02 0.18 0.42;    % Dark navy - 40 degrees
    0.02 0.35 0.65;    % Navy blue - 60 degrees
    0.00 0.55 0.82;    % Medium blue - 80 degrees
    0.45 0.75 0.95     % Light blue - 120 degrees
];

figure('Color','w')
hold on
grid on
box on

n_opt_all = zeros(1,length(theta_values));
kappa_min_all = zeros(1,length(theta_values));

% Step 2 : Change the corner angle

for j = 1:length(theta_values)

    theta = deg2rad(theta_values(j));
    ct = cos(theta);

    kappa_max = zeros(1,length(n_values));

    % Step 3 : Change the ratio n

    for k = 1:length(n_values)

        n = n_values(k);

        % Geometric parameters
        d = LT/(2*n+1);
        c = n*d;

        % Step 4 : Analytical curvature
        % Equations 17 and 47
        % Coefficients corrected for consistency with Eq. 9

        a1 = (1-ct)*(72-72*n+18*n^2);

        a2 = 288*(ct-1) + 288*n*(1-ct) ...
           - 72*n^2*(1-ct);

        a3 = 432*(1-ct) + 432*n*(ct-1) ...
           + n^2*(116-100*ct);

        a4 = 288*(ct-1) + 288*n*(1-ct) ...
           + 48*n^2*(ct-2);

        a5 = 72*(1-ct) - 60*n*(1-ct) ...
           + 6*n^2*(5+ct);

        a6 = 24*n*(ct-1) + 8*n^2*(2-ct);

        a7 = 12*n*(1-ct) - 12*n^2;

        % Polynomial A(u) - Equation 47

        A = a1*u.^8 ...
          + a2*u.^7 ...
          + a3*u.^6 ...
          + a4*u.^5 ...
          + a5*u.^4 ...
          + a6*u.^3 ...
          + a7*u.^2 ...
          + n^2;

        % Polynomial in Equation 17

        F = n*u - 2*u ...
          - 2*n*u.^3 + n*u.^4 ...
          + 4*u.^3 - 2*u.^4 + 1;

        % Analytical curvature - corrected normalization

        kappa = abs(-12*n*u.*sin(theta)*(2*n+1) ...
              .*(u-1).*F) ...
              ./ (5*LT*A.^(3/2));

        % Step 5 : Maximum curvature for current n

        kappa_max(k) = max(kappa);

    end

    % Step 6 : Find the optimal ratio

    [kappa_min,index] = min(kappa_max);

    n_opt = n_values(index);

    n_opt_all(j) = n_opt;
    kappa_min_all(j) = kappa_min;

    % Plot maximum curvature versus n

    plot(n_values,kappa_max, ...
        'Color',colors(j,:), ...
        'LineWidth',2.8)

    % Mark the minimum

    plot(n_opt,kappa_min,'o', ...
        'Color',colors(j,:), ...
        'MarkerFaceColor','w', ...
        'MarkerSize',8, ...
        'LineWidth',2, ...
        'HandleVisibility','off')

    fprintf('Angle = %d deg, n_opt = %.3f, kappa_min = %.3f\n', ...
        theta_values(j),n_opt,kappa_min);

end

% Step 7 : Graph settings

xlabel('Control Point Ratio ($n$)')

ylabel('Maximum Curvature ($\kappa_{\max}$)')

title('Maximum Curvature for Different Corner Angles')

legend({'$\theta=40^\circ$', ...
        '$\theta=60^\circ$', ...
        '$\theta=80^\circ$', ...
        '$\theta=120^\circ$'}, ...
        'Location','northoutside', ...
        'Orientation','horizontal', ...
        'Interpreter','latex', ...
        'FontSize',12)

xlim([0.1 2])
ylim([0 10])

set(gcf,'Position',[100 100 950 600])

