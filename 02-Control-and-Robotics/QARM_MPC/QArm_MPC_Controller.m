function [u,z_next,flag] = QArm_MPC_Controller( ...
    x,u_prev,z_prev,r_horizon)
%#codegen
%% 1. MPC configuration
Np = 40;
blocks = [1 4 5 10 20];
Nb = 5;
block_map = repelem(1:Nb,blocks);
nz = 15;
%% 2. Input dimensions
x = double(x(:));
u_prev = double(u_prev(:));
z_prev = double(z_prev(:));
%% 3. MPC weights
Q = diag([33 250 40 20]);
Qv = diag([10 10 15 0.1]);
R = diag([0.05 0.09 0.2]);
S = diag([2 2 2]);
Qf = 10*Q;
Wx = blkdiag(Q,Qv);
Wf = blkdiag(Qf,Qv);
%% 4. Constraints
umin = -0.8;
umax = 0.8;
lb = umin*ones(nz,1);
ub = umax*ones(nz,1);
du_max = [0.08;0.10;0.05];
vmax = [1.50;1.50;1.50];
%% 5. QP solver
options = optimoptions('quadprog', ...
    'Algorithm','active-set', ...
    'Display','off', ...
    'MaxIterations',300, ...
    'ConstraintTolerance',1e-6, ...
    'OptimalityTolerance',1e-5, ...
    'UseCodegenSolver',true);
%% 6. MPC optimization
[u,z_new,flag] = ltv_mpc_step( ...
    x,u_prev,z_prev,r_horizon, ...
    block_map,Wx,Wf,R,S, ...
    lb,ub,du_max,vmax,options);
%% 7. Check solver status
if flag <= 0 || any(~isfinite(u))
    u = u_prev;
    z_new = repmat(u_prev(1:3),Nb,1);
    if flag > 0
        flag = -99;
    end
end
u = min(umax,max(umin,u));
u(4) = 0;
%% 8. Warm-start
Z = reshape(z_new,3,Nb);
Uplan = Z(:,block_map);
Ushift = [Uplan(:,2:Np),Uplan(:,end)];
Zshift = zeros(3,Nb);
for b = 1:Nb
    ib = block_map == b;
    Zshift(:,b) = mean(Ushift(:,ib),2);
end
z_next = min(ub,max(lb,Zshift(:)));
end
% Discrete model linearization
function [A,B,c] = linearize_model(x,u)
    nx = 8;
    nu = 3;
    A = zeros(nx,nx);
    B = zeros(nx,nu);
    f0 = QArm_DiscreteFast(x,u);
    for j = 1:nx
        dx = zeros(nx,1);
        h = 1e-5*max(1,abs(x(j)));
        dx(j) = h;
        fp = QArm_DiscreteFast(x+dx,u);
        fm = QArm_DiscreteFast(x-dx,u);
        A(:,j) = (fp-fm)/(2*h);
    end
    for j = 1:nu
        du = zeros(4,1);
        h = 1e-5;
        du(j) = h;
        fp = QArm_DiscreteFast(x,u+du);
        fm = QArm_DiscreteFast(x,u-du);
        B(:,j) = (fp-fm)/(2*h);
    end
    c = f0-A*x-B*u(1:3);
end
% LTV-MPC optimization
function [u,z,flag] = ltv_mpc_step( ...
    x,u_prev,z0,Ref,block_map, ...
    Wx,Wf,R,S,lb,ub,du_max,vmax,options)
    nx = 8;
    nu = 3;
    Np = length(block_map);
    nz = length(z0);
    %% 1. Local discrete model
    [A,B,c] = linearize_model(x,u_prev);
    %% 2. Prediction matrices
    P = zeros(nx*Np,1);
    L = zeros(nx*Np,nz);
    Mu = zeros(nu*Np,nz);
    Md = zeros(nu*Np,nz);
    d0 = zeros(nu*Np,1);
    xp = x;
    D = zeros(nx,nz);
    Du_last = zeros(nu,nz);
    H = zeros(nz,nz);
    f = zeros(nz,1);
    for k = 1:Np
        b = block_map(k);
        Du = zeros(nu,nz);
        cols = (b-1)*nu+(1:nu);
        Du(:,cols) = eye(nu);
        %% Affine state prediction
        xp = A*xp+c;
        D = A*D+B*Du;
        ix = (k-1)*nx+(1:nx);
        iu = (k-1)*nu+(1:nu);
        P(ix) = xp;
        L(ix,:) = D;
        Mu(iu,:) = Du;
        %% PWM variation
        Ddelta = Du-Du_last;
        offset = zeros(nu,1);
        if k == 1
            offset = -u_prev(1:3);
        end
        Md(iu,:) = Ddelta;
        d0(iu) = offset;
        Du_last = Du;
        %% Tracking objective
        xr = [Ref(:,k);zeros(4,1)];
        Wk = Wx;
        if k == Np
            Wk = Wf;
        end
        e = xp-xr;
        H = H + 2*( ...
            D'*Wk*D + ...
            Du'*R*Du + ...
            Ddelta'*S*Ddelta);
        f = f + 2*( ...
            D'*Wk*e + ...
            Ddelta'*S*offset);
    end
    %% 3. PWM rate constraints
    dumax = repmat(du_max,Np,1);
    Aineq = [Md;-Md];
    bineq = [dumax-d0;
             dumax+d0];
    %% 4. Predicted velocity soft constraints
    % Add one slack variable per predicted velocity
    iv = zeros(3*Np,1);
    for k = 1:Np
        iv((k-1)*3+(1:3)) = ...
            (k-1)*nx+(5:7);
    end
    Lv = L(iv,:);
    Pv = P(iv);
    nv = length(iv);
    Vmax = repmat(vmax,Np,1);
    %% Shared slack for velocity constraints
    Aqp = [Aineq,zeros(size(Aineq,1),1);
           Lv,-ones(nv,1);
          -Lv,-ones(nv,1)];
    bqp = [bineq;
           Vmax-Pv;
           Vmax+Pv];
    %% 5. QP objective
    H = (H+H')/2+1e-6*eye(nz);
    Hqp = blkdiag(H,2e5);
    fqp = [f;1e3];
    lbqp = [lb;0];
    ubqp = [ub;inf];
    %% Feasible warm-start initialization
zinit_u = min(ub,max(lb,z0));
u_last = u_prev(1:3);
for b = 1:5
    cols = (b-1)*3+(1:3);
    lower = max(lb(cols),u_last-du_max);
    upper = min(ub(cols),u_last+du_max);
    zinit_u(cols) = min(upper, ...
                       max(lower,zinit_u(cols)));
    u_last = zinit_u(cols);
end
v_init = Pv + Lv*zinit_u;
slack_init = max([0;
                  v_init-Vmax;
                 -v_init-Vmax]);
zinit = [zinit_u;slack_init+1e-8];
    %% 6. Solve QP
    [sol,~,flag] = quadprog( ...
        Hqp,fqp,Aqp,bqp,[],[], ...
        lbqp,ubqp,zinit,options);
    %% 7. First optimal command
    if flag > 0 && ...
            ~isempty(sol) && ...
            all(isfinite(sol))
        z = sol(1:nz);
        u = [z(1:3);0];
    else
        z = z0;
        u = u_prev;
    end
end