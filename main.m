
clear all;
close all;
clc;
%
%% funnel
load params %robot params set in setup.m
%select which simulations to run
%runs: {name, params.funnel, params.CBF}; all use same x0, reference, funnel
runs={'CBF',true,true; 'funnel',true,false; 'PPC',false,false};
Tsim = 5;
params.psi=1e-2*[1;1e2];%constant funnel; position; velocity
params.ppc(1)=params.psi(1)/sqrt(n);%scale funnel for PPC, which uses boxes isntead of 2-norm
params.ppc(2)=2*params.psi(2);%velocity bound can be set arbitrary, started from funnel and scaled until initial condition contained
params.ppc_k=[1;10];%gains for PPC [k1;k2]; k2=1 cannot compensate gravity (torque cap 12.2*k2 Nm with truncation)
params.barrier_min=1e-10;

params.t_interpol=4;
params.lambda_min=1e-3;
params.lambda_max=1e3;
%params.torque_max=44;%Nm
params.omega_ref=200/5;%frequency sinusoid
params.tau_ref=3;%amplitude
%initial condition in funnel, but perturbed from refrence
rng(1); %fixed seed: same x0 for all controllers
x0=[rand(n,1);zeros(n,1)];
%normalize to make sure inside funnel and PPC funnel, pick smallest
x0=x0*0.5*min(params.psi(1)/norm(x0(1:n),2),params.ppc(1)/norm(x0(1:n),inf)); 
x0=x0+[params.q0;zeros(n,1)];
%% simulate all controllers
for r=1:size(runs,1)
params.funnel=runs{r,2};params.CBF=runs{r,3};
fprintf('--- run %s ---\n',runs{r,1});
clear x sol %reset from previous run
Ts=5*1e-3;
N=Tsim/Ts;
%pre-allocate
lambda=NaN(N,1);t=NaN(N,1);b=NaN(N,1);xi=NaN(2*n,N);
q_des=NaN(n,N);dq_des=NaN(n,N);tau=NaN(n,N);tau_ref=NaN(n,N);psi=NaN(2,N);
t(1)=0;
x(:,1)=x0;
options = odeset('RelTol',1e-6,'AbsTol',1e-6); % As Option: resolution of the simulator
if params.CBF && params.funnel
%CBF: lambda updated every Ts, so simulate interval by interval
for k=1:N
if mod(k,100)==0, k/N, end %show progress
[lambda(k)] = CBF(t(k), x(:,k),robot,params);   
%simulate cont. time (with constant lambda)
tspan=[t(k),t(k)+Ts];
sol = ode15s(@(t,x) robotDynamics(t, x, lambda(k),robot,params), tspan, x(:,k),options);
t(k+1)=sol.x(end);
x(:,k+1)=sol.y(:,end);
end
else
%fixed lambda or PPC: controller does not change between samples,
%so one continuous simulation (no solver restarts), evaluated on the same grid
lambda(:)=1;%standard funnel controller (unused for PPC)
sol = ode15s(@(t,x) robotDynamics(t, x, 1,robot,params), [0,Tsim], x0,options);
t=(0:N)'*Ts;
x=deval(sol,t);
end
%logging on sample grid (same as before)
for k=1:N
[q_des(:,k),dq_des(:,k),psi(:,k),tau_ref(:,k)] = reference(t(k),robot,params);
if params.funnel 
[tau(:,k),b(k)] = funnel(t(k), x(:,k),lambda(k),robot,params);    
else
[tau(:,k),xi(:,k)] = PPC(t(k), x(:,k),robot,params);   
end
end
%%
save(['Results/result_',runs{r,1}])
end %runs
    %%

function [dx,tau] = robotDynamics(t, x,lambda, robot,params)
    n = numel(robot.homeConfiguration);  % Number of DOFs
    q = x(1:n);
    dq = x(n+1:end);
    t;
    % Compute dynamics terms
    M = massMatrix(robot, q);
    C = velocityProduct(robot, q, dq);   % C(q,dq)*dq
    G = gravityTorque(robot, q);
    if params.funnel
    %compute torque from funnel
     [tau,b] = funnel(t, x,lambda,robot,params);    
    else
     [tau,xi] = PPC(t, x,robot,params);    
    end
     ddq = M \ (tau - C - G);
    dx = [dq; ddq];
end
function [q_des,dq_des,psi,tau_ref] = reference(t,robot,params)
 n = numel(robot.homeConfiguration);  % Number of DOFs
 psi=params.psi; %constant funnel for now
%quadratic interpolation/cubic spline
s=min(t / params.t_interpol,1);
q_des = params.q_0 + (3*s^2-2*s^3) *(params.q_des-params.q_0);
dq_des = (6*s-6*s^2)/params.t_interpol *(params.q_des-params.q_0);
tau_ref=gravityTorque(robot, q_des)+ones(n,1)*sin(params.omega_ref*t)*params.tau_ref;
end

function [tau,b] = funnel(t, x,lambda,robot,params)
[beta_1,beta_2,b]=funnel_var(t, x,robot,params);
tau_0=-beta_2/b;
tau=lambda*tau_0;
end

function [beta_1,beta_2,b]=funnel_var(t, x,robot,params)
%compute aux variables funnel
n=length(x)/2;
q=x(1:n);dq=x(n+1:2*n);
[q_des,dq_des,psi,tau_ref] = reference(t,robot,params);
beta_1=(q-q_des)/psi(1);
beta_2=(dq-dq_des)/psi(2)+beta_1/(1-norm(beta_1,2)^2);
b=0.5*(1-norm(beta_2,2)^2);%this barrier =0 <-> crash
if  b<0
    error('warning: outside of funnel...')
end
end

function [tau,xi] = PPC(t, x,robot,params)
%low-complexity PPC [5] (Bechlioulis & Rovithakis 2014)
n=length(x)/2;
q=x(1:n);dq=x(n+1:2*n);
q_des = reference(t,robot,params);
           %transformation T_f
xi1=(q-q_des)/params.ppc(1);          %normalized position error, eq (8)
a1=-params.ppc_k(1)*PPC_trafo(xi1);           %intermediate control (virtual velocity), eq (4)
xi2=(dq-a1)/params.ppc(2);            %normalized velocity error, eq (9)
if max(abs([xi1;xi2]))>=1
    error('PPC: left performance bounds')
end
tau=-params.ppc_k(2)*PPC_trafo(xi2);          %control law, eq (7)
xi=[xi1;xi2];                         %for logging (all entries must stay in (-1,1))
end

function T=PPC_trafo(s)
T=log((1+s)./(1-s)); 
end  

function lambda=CBF(t, x,robot,params)
%relative degree r=2 currently hard coded
[beta_1,beta_2,b]=funnel_var(t, x,robot,params);
[q_des,dq_des,psi,tau_ref] = reference(t,robot,params);
tau_0=-beta_2/b;
%optimize over lambda    
lambda_temp=tau_ref'*tau_0/(tau_0'*tau_0);
lambda=max(min(lambda_temp,params.lambda_max),params.lambda_min);
end
 
