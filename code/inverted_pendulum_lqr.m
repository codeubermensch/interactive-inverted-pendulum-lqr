function inverted_pendulum_lqr()
% INVERTED_PENDULUM_LQR
% State-space analysis + live LQR simulation of an inverted pendulum on a cart.
%
% Run:  inverted_pendulum_lqr      (needs Control System Toolbox)
%
% Part 1 (command window): A,B,C,D, state equations, eigenvalues + stability,
%                          transfer functions, controllability, observability
% Part 2 (figure window) : live nonlinear simulation. Type Q and R, press
%                          APPLY LQR, and the controller updates instantly.

clc; close all;

%% ================= 1. PARAMETERS =================
M = 1;      % cart mass            [kg]
m = 0.2;    % pendulum mass        [kg]
l = 0.5;    % pendulum length      [m]
g = 10;     % gravity              [m/s^2]
b = 0;      % cart friction        [N.s/m]

%% ================= 2. STATE-SPACE MODEL =================
% states: x1 = cart position, x2 = cart velocity,
%         x3 = pendulum angle from upright (rad, + = leaning right),
%         x4 = pendulum angular velocity
% input : u  = horizontal force on the cart [N]
A = [0   1          0               0;
     0  -b/M       -m*g/M           0;
     0   0          0               1;
     0   b/(M*l)    (M+m)*g/(M*l)   0];
B = [0; 1/M; 0; -1/(M*l)];
C = [1 0 0 0;      % output 1: cart position
     0 0 1 0];     % output 2: pendulum angle
D = [0; 0];
nStates = size(A,1);

fprintf('=============================================================\n');
fprintf('   INVERTED PENDULUM ON A CART  -  STATE SPACE ANALYSIS\n');
fprintf('=============================================================\n');
fprintf('M = %.2f kg, m = %.2f kg, l = %.2f m, g = %.1f m/s^2, b = %.2f\n\n', M, m, l, g, b);

disp('A ='); disp(A);
disp('B ='); disp(B);
disp('C ='); disp(C);
disp('D ='); disp(D);

fprintf('State equations  (x_dot = A x + B u,  y = C x + D u)\n');
fprintf('  x1_dot = x2\n');
fprintf('  x2_dot = %+.4f x2 %+.4f x3 %+.4f u\n', A(2,2), A(2,3), B(2));
fprintf('  x3_dot = x4\n');
fprintf('  x4_dot = %+.4f x2 %+.4f x3 %+.4f u\n', A(4,2), A(4,3), B(4));
fprintf('  y1 = x1   (cart position)\n');
fprintf('  y2 = x3   (pendulum angle)\n\n');

%% ================= 3. EIGENVALUES AND STABILITY =================
fprintf('------------- EIGENVALUES AND STABILITY -------------\n');
ev = eig(A);
disp('Eigenvalues of A:'); disp(ev);
tol = 1e-6;
if all(real(ev) < -tol)
    fprintf('System is STABLE as all eigenvalues are negative.\n\n');
else
    fprintf('System is NOT STABLE.\n');
    for ii = 1:numel(ev)
        if real(ev(ii)) > tol
            fprintf('   eigenvalue %+.4f is positive  -> unstable mode (pendulum falls)\n', real(ev(ii)));
        elseif abs(real(ev(ii))) <= tol
            fprintf('   eigenvalue %+.4f is zero      -> marginal (cart position/velocity, no restoring force)\n', real(ev(ii)));
        end
    end
    fprintf('\n');
end

%% ================= 4. TRANSFER FUNCTION =================
fprintf('------------- TRANSFER FUNCTIONS -------------\n');
[num, den] = ss2tf(A, B, C, D, 1);
num(abs(num) < 1e-9) = 0;
den(abs(den) < 1e-9) = 0;
Gx  = minreal(tf(num(1,:), den));   % cart position / force
Gth = minreal(tf(num(2,:), den));   % pendulum angle / force
disp('X(s)/U(s)  (cart position / force):');     Gx
disp('Theta(s)/U(s)  (pendulum angle / force):'); Gth
pth = pole(Gth);
fprintf('Poles of Theta(s)/U(s): '); fprintf('%+.4f  ', pth); fprintf('\n\n');

%% ================= 5. CONTROLLABILITY / OBSERVABILITY =================
fprintf('------------- CONTROLLABILITY -------------\n');
Co = ctrb(A, B);
disp('Controllability matrix [B AB A^2B A^3B] ='); disp(Co);
rc = rank(Co);
fprintf('rank(Co) = %d,  number of states = %d\n', rc, nStates);
if rc == nStates
    fprintf('Rank = number of states -> system is CONTROLLABLE.\n\n');
else
    fprintf('Rank < number of states -> system is NOT controllable. LQR cannot be designed.\n');
    return
end

fprintf('------------- OBSERVABILITY -------------\n');
Ob = obsv(A, C);
ro = rank(Ob);
fprintf('rank(Ob) = %d,  number of states = %d\n', ro, nStates);
if ro == nStates
    fprintf('Rank = number of states -> system is OBSERVABLE.\n\n');
else
    fprintf('System is NOT observable.\n\n');
end

%% ================= 6. LQR DESIGN (defaults) =================
fprintf('------------- LQR DESIGN -------------\n');
fprintf('Minimise  J = integral( x''Qx + u''Ru ) dt   ->   u = -K x\n');
Qdef = [0.01 0.01 0.01 0.01];   % deliberately weak starting values
Rdef = 100;
Q = diag(Qdef);
R = Rdef;
[K0, ~, E0] = lqr(A, B, Q, R);
disp('Starting Q ='); disp(Q);
fprintf('Starting R = %g\n', R);
disp('K = lqr(A,B,Q,R) ='); disp(K0);
fprintf('Closed-loop eigenvalues (A-BK): '); fprintf('%+.3f%+.3fi  ', [real(E0) imag(E0)]'); fprintf('\n\n');
fprintf('A simulation window is now open. The controller starts OFF so the\n');
fprintf('pendulum falls. Edit Q and R in the window and press APPLY LQR.\n');

%% ================= 7. LIVE SIMULATION WINDOW =================
xLim  = 2.5;     % cart hits the end of the track at +-xLim [m]
uMax  = 30;      % actuator force limit [N]
th0   = 0.15;    % initial tilt [rad] (about 8.6 deg)

K = zeros(1,4);  % controller gain (zero = open loop)
ctrlOn = false;
xref = 0;
X = [0; 0; th0; 0];
tSim = 0;
lastU = 0;
pushF = 0; pushEnd = -1;
failing = false; failTic = tic; failMsg = '';
lastStatus = '';
tH = []; xH = []; thH = [];

fig = figure('Name','Inverted pendulum - live LQR simulation','NumberTitle','off', ...
             'Color','w','Position',[60 40 1200 720]);

% ---- animation axes
axAnim = axes('Parent',fig,'Units','normalized','Position',[0.04 0.66 0.92 0.30]);
hold(axAnim,'on'); box(axAnim,'on'); grid(axAnim,'on');
set(axAnim,'XLim',[-3 3],'YLim',[-0.4 0.8],'DataAspectRatio',[1 1 1]);
title(axAnim,'Inverted pendulum on a cart  (nonlinear plant, LQR feedback u = -K(x - x_{ref}))');
plot(axAnim,[-3 3],[0 0],'k-','LineWidth',2);
plot(axAnim,[-xLim -xLim],[0 0.25],'r-','LineWidth',5);
plot(axAnim,[ xLim  xLim],[0 0.25],'r-','LineWidth',5);
hTarget = plot(axAnim,0,-0.05,'gv','MarkerFaceColor','g','MarkerSize',9);
hCart   = patch('Parent',axAnim,'XData',[0 0 0 0],'YData',[0 0 0 0],'FaceColor',[0.2 0.45 0.85]);
hWheel  = plot(axAnim,[0 0],[0.02 0.02],'ko','MarkerFaceColor',[0.3 0.3 0.3],'MarkerSize',7);
hRod    = line('Parent',axAnim,'XData',[0 0],'YData',[0 0],'Color',[0.85 0.1 0.1],'LineWidth',4);
hBob    = plot(axAnim,0,0,'o','MarkerSize',16,'MarkerFaceColor','k','MarkerEdgeColor','k');
hStatus = text(axAnim,0,0.70,'','HorizontalAlignment','center','FontSize',12,'FontWeight','bold');
hInfoTx = text(axAnim,-2.95,0.70,'','HorizontalAlignment','left','FontSize',9,'FontName','Courier New');

% ---- live plots
axTh = axes('Parent',fig,'Units','normalized','Position',[0.06 0.37 0.50 0.22]);
hold(axTh,'on'); grid(axTh,'on'); box(axTh,'on');
hTh = plot(axTh,0,0,'b','LineWidth',1.5);
set(axTh,'YLim',[-100 100]); ylabel(axTh,'\theta [deg]');
title(axTh,'Pendulum angle');

axX = axes('Parent',fig,'Units','normalized','Position',[0.06 0.08 0.50 0.22]);
hold(axX,'on'); grid(axX,'on'); box(axX,'on');
hX = plot(axX,0,0,'Color',[0.85 0.4 0],'LineWidth',1.5);
set(axX,'YLim',[-3 3]); ylabel(axX,'x [m]'); xlabel(axX,'time [s]');
title(axX,'Cart position');

% ---- control panel
pnl = uipanel('Parent',fig,'Title','LQR design   (Q = diag(q1,q2,q3,q4),  R)','Units','normalized', ...
              'Position',[0.60 0.03 0.38 0.58],'BackgroundColor','w','FontSize',11);
qLabels = {'q1: x','q2: x_dot','q3: theta','q4: theta_dot'};
eQ = gobjects(1,4);
for jj = 1:4
    xp = 0.03 + (jj-1)*0.24;
    uicontrol('Parent',pnl,'Style','text','Units','normalized','Position',[xp 0.86 0.22 0.07], ...
              'String',qLabels{jj},'BackgroundColor','w','FontSize',9);
    eQ(jj) = uicontrol('Parent',pnl,'Style','edit','Units','normalized','Position',[xp 0.77 0.22 0.09], ...
                       'String',num2str(Qdef(jj)),'FontSize',11);
end
uicontrol('Parent',pnl,'Style','text','Units','normalized','Position',[0.03 0.65 0.20 0.08], ...
          'String','R (effort)','BackgroundColor','w','FontSize',10,'HorizontalAlignment','left');
eR = uicontrol('Parent',pnl,'Style','edit','Units','normalized','Position',[0.24 0.65 0.20 0.09], ...
               'String',num2str(Rdef),'FontSize',11);
uicontrol('Parent',pnl,'Style','text','Units','normalized','Position',[0.50 0.65 0.30 0.08], ...
          'String','Target x [m]','BackgroundColor','w','FontSize',10,'HorizontalAlignment','left');
eRef = uicontrol('Parent',pnl,'Style','edit','Units','normalized','Position',[0.80 0.65 0.17 0.09], ...
                 'String','0','FontSize',11,'Callback',@onTarget);

uicontrol('Parent',pnl,'Style','pushbutton','Units','normalized','Position',[0.03 0.50 0.46 0.12], ...
          'String','APPLY LQR  (controller ON)','FontSize',10,'FontWeight','bold', ...
          'BackgroundColor',[0.6 0.9 0.6],'Callback',@onApply);
uicontrol('Parent',pnl,'Style','pushbutton','Units','normalized','Position',[0.51 0.50 0.46 0.12], ...
          'String','Controller OFF','FontSize',10,'Callback',@onOff);
uicontrol('Parent',pnl,'Style','pushbutton','Units','normalized','Position',[0.03 0.36 0.30 0.11], ...
          'String','Reset','FontSize',10,'Callback',@onReset);
uicontrol('Parent',pnl,'Style','pushbutton','Units','normalized','Position',[0.35 0.36 0.30 0.11], ...
          'String','Push <-','FontSize',10,'Callback',@onPushL);
uicontrol('Parent',pnl,'Style','pushbutton','Units','normalized','Position',[0.67 0.36 0.30 0.11], ...
          'String','Push ->','FontSize',10,'Callback',@onPushR);
hInfo = uicontrol('Parent',pnl,'Style','text','Units','normalized','Position',[0.03 0.02 0.94 0.31], ...
                  'BackgroundColor','w','FontName','Courier New','FontSize',9,'HorizontalAlignment','left', ...
                  'String',{'Controller is OFF (open loop) - pendulum falls.', ...
                            'Starting Q, R are weak. Try:', ...
                            '  q1=1 q2=1 q3=1 q4=1  R=100', ...
                            '  q1=10 q2=1 q3=100 q4=1  R=1', ...
                            'then press APPLY LQR.'});

resetSim();
drawScene();

%% ----------------- main real-time loop -----------------
tLast = tic;
while ishandle(fig)
    dtw = min(toc(tLast), 0.05);
    tLast = tic;

    if ~failing
        nsub = max(1, ceil(dtw/0.005));
        hStep = dtw/nsub;
        for kk = 1:nsub
            lastU = ctrlForce(X, tSim);
            X = rk4step(X, lastU, hStep);
            tSim = tSim + hStep;
        end
        if abs(X(1)) > xLim
            failing = true; failTic = tic;
            failMsg = 'CART HIT THE END OF THE TRACK - increase q1, q2 (weight on cart)';
        elseif abs(X(3)) > pi/2
            failing = true; failTic = tic;
            failMsg = 'PENDULUM FELL - resetting...';
        end
        tH(end+1) = tSim; xH(end+1) = X(1); thH(end+1) = X(3)*180/pi; %#ok<AGROW>
        keep = tH >= tSim - 10;
        tH = tH(keep); xH = xH(keep); thH = thH(keep);
    elseif toc(failTic) > 1.5
        resetSim();
    end

    % status line
    if failing
        st = failMsg; colr = [0.8 0 0];
    elseif ~ctrlOn
        st = 'CONTROLLER OFF - pendulum falling'; colr = [0.8 0 0];
    elseif abs(X(3)) < 0.035 && abs(X(4)) < 0.1 && abs(X(2)) < 0.1
        st = 'BALANCED'; colr = [0 0.6 0];
    elseif abs(X(3)) < 0.1 && abs(X(1) - xref) > 1.5
        st = 'Pendulum up but cart is drifting - increase q1, q2'; colr = [0.85 0.45 0];
    else
        st = 'Controller ON - stabilising...'; colr = [0.85 0.45 0];
    end
    if ~strcmp(st, lastStatus)
        set(hStatus,'String',st,'Color',colr);
        lastStatus = st;
    end

    drawScene();
    set(hInfoTx,'String',sprintf('t=%5.1f s  x=%5.2f m  theta=%6.1f deg  u=%6.1f N', ...
                 tSim, X(1), X(3)*180/pi, lastU));
    set(hTh,'XData',tH,'YData',thH);
    set(hX ,'XData',tH,'YData',xH);
    xl = [max(0,tSim-10) max(10,tSim)];
    set(axTh,'XLim',xl); set(axX,'XLim',xl);
    drawnow;
end
disp('Simulation window closed.');

%% ================= nested helper functions =================
    function dX = fdyn(Xs, uf)
        % full NONLINEAR cart-pendulum equations (theta = 0 is upright)
        sn = sin(Xs(3)); cs = cos(Xs(3));
        xdd  = (uf - b*Xs(2) + m*l*Xs(4)^2*sn - m*g*sn*cs) / (M + m*sn^2);
        thdd = (g*sn - xdd*cs) / l;
        dX = [Xs(2); xdd; Xs(4); thdd];
    end

    function Xn = rk4step(Xs, uf, h)
        k1 = fdyn(Xs, uf);
        k2 = fdyn(Xs + h/2*k1, uf);
        k3 = fdyn(Xs + h/2*k2, uf);
        k4 = fdyn(Xs + h*k3, uf);
        Xn = Xs + h/6*(k1 + 2*k2 + 2*k3 + k4);
    end

    function uf = ctrlForce(Xs, tNow)
        uf = 0;
        if ctrlOn
            uf = -K * (Xs - [xref; 0; 0; 0]);
        end
        if tNow < pushEnd
            uf = uf + pushF;
        end
        uf = max(-uMax, min(uMax, uf));
    end

    function drawScene()
        cw = 0.30; ch = 0.15; y0 = 0.02;
        px = X(1); th = X(3);
        set(hCart,'XData',[px-cw/2 px+cw/2 px+cw/2 px-cw/2],'YData',[y0 y0 y0+ch y0+ch]);
        set(hWheel,'XData',[px-0.09 px+0.09]);
        pivx = px; pivy = y0 + ch;
        tipx = pivx + l*sin(th); tipy = pivy + l*cos(th);
        set(hRod,'XData',[pivx tipx],'YData',[pivy tipy]);
        set(hBob,'XData',tipx,'YData',tipy);
        set(hTarget,'XData',xref);
    end

    function resetSim()
        X = [0; 0; th0; 0];
        tSim = 0; lastU = 0;
        pushEnd = -1; failing = false;
        tH = []; xH = []; thH = [];
    end

    function ok = designLQR()
        ok = false;
        qv = zeros(1,4);
        for jj2 = 1:4
            qv(jj2) = str2double(get(eQ(jj2),'String'));
        end
        Rv = str2double(get(eR,'String'));
        if any(~isfinite(qv)) || any(qv < 0) || ~isfinite(Rv) || Rv <= 0
            set(hInfo,'String',{'Invalid input:','all q must be >= 0 and R must be > 0'});
            return
        end
        try
            [Kn, ~, En] = lqr(A, B, diag(qv), Rv);
        catch ME
            set(hInfo,'String',{'lqr failed:', ME.message});
            return
        end
        Q = diag(qv); R = Rv; K = Kn;
        fprintf('\n---- LQR applied ----\n');
        disp('Q ='); disp(Q);
        fprintf('R = %g\n', R);
        disp('K ='); disp(K);
        fprintf('Closed-loop eigenvalues (A-BK): ');
        fprintf('%+.3f%+.3fi  ', [real(En) imag(En)]'); fprintf('\n');
        if all(real(En) < 0)
            fprintf('All closed-loop eigenvalues negative -> linear closed loop is STABLE.\n');
        end
        set(hInfo,'String',{ ...
            sprintf('Q = diag(%g, %g, %g, %g)', qv), ...
            sprintf('R = %g', Rv), ...
            sprintf('K = [%.2f  %.2f  %.2f  %.2f]', K), ...
            'Closed-loop poles (A-BK):', ...
            ['  ' sprintf('%.2f%+.2fi   ', [real(En) imag(En)]')], ...
            sprintf('Force limit = %g N', uMax)});
        ok = true;
    end

    function onApply(~,~)
        if designLQR()
            ctrlOn = true;
        end
    end

    function onOff(~,~)
        ctrlOn = false;
    end

    function onReset(~,~)
        resetSim();
    end

    function onPushL(~,~)
        pushF = -8; pushEnd = tSim + 0.1;
    end

    function onPushR(~,~)
        pushF = 8; pushEnd = tSim + 0.1;
    end

    function onTarget(~,~)
        v = str2double(get(eRef,'String'));
        if isfinite(v)
            xref = max(-(xLim-0.4), min(xLim-0.4, v));
        end
        set(eRef,'String',num2str(xref));
    end
end