clc;
clear;
close all;

%-------------------------------Parameters---------------------------------

syms r;
syms x(t);
syms T;
syms theta(t);

%-------------------------------Equations----------------------------------

%Motion Equations:
x1 = x;
x2 = x1 + r*sin(theta);

y1 = 0;
y2 = -r*cos(theta);

%Velocity Equations:
vx1 = diff(x1);
vx2 = diff(x2);

vy1 = 0;
vy2 = diff(y2);

%Acceleration equations:
ax1 = diff(vx1);
ax2 = diff(vx2);

ay1 = 0;
ay2 = diff(vy2);

%-------------------------------First Initials-----------------------------

m1 = 2 ; m2 = 5 ; r = 3; g = 9.807 ; k = 3;

%-------------------------------Equations----------------------------------

equation(1) = -k*x + T*sin(theta) == m1*ax1;
equation(2) = -T*cos(theta) - m1*g == 0;
equation(3) = -T*sin(theta) == m2*ax2;
equation(4) = T*cos(theta) - m2*g == m2*ay2;

f = cos(theta);
T = -m1*(g/f);

MainEquation(1) = subs(equation(1));
MainEquation(2) = subs(equation(3));

%---------------------------------Solving----------------------------------

[a,b] = odeToVectorField(MainEquation(1), MainEquation(2)) ;
answer = matlabFunction(a,'Vars',{'t','Y'});
tspan = 60;
x = 15;
theta = pi/2;
Y0 = [x 0 theta 0];
options= odeset('RelTol',1.0e-6);
FinalAnswer = ode45(answer,[0 60],[x 0 theta 0],options);

%----------------------------Plots And Graphs------------------------------

xtranspos = FinalAnswer.x';
ytranspos = FinalAnswer.y';

figure(1)
plot(xtranspos,ytranspos(:,1),'red','LineWidth',1.5);
title('\theta','FontSize',16);
xlabel('Time(s)');
ylabel('Motion (rad/s)');
hold on;

figure(2)
plot(xtranspos,ytranspos(:,2),'green','LineWidth',1.5);
title('$\dot{\theta}$','Interpreter','latex','FontSize',16);
xlabel('Time(s)');
ylabel('Motion (rad/s)');
hold on;

figure(3)
plot(xtranspos,ytranspos(:,3),'black','LineWidth',1.5);
title('x','FontSize',16);
xlabel('Time(s)');
ylabel('Motion (rad/s)');
hold on;

figure(4)
plot(xtranspos,ytranspos(:,4),'blue','LineWidth',1.5);
title('$\dot{x}$', 'Interpreter','latex','FontSize',16);
xlabel('Time(s)');
ylabel('Motion (rad/s)');
hold on;

%---------------------------End Of First Conditions------------------------
