%% analyze_results.m
% Loads all results from Results/, makes plots for each controller and
% comparison plots, and computes a table of metrics.
% Proposed controller (CBF, optimised lambda) keeps the original figure
% names (Configuration, Velocity, Torque, Lambda); other controllers get a
% suffix (_fixedLambda, _PPC).
clear all
close all
clc
%% runs: {result file, figure suffix, display name}
runs={'Results/result_CBF.mat',    '',            'Proposed';
      'Results/result_funnel.mat', '_fixedLambda','Funnel';
      'Results/result_PPC.mat',    '_PPC',        'PPC'};
fig_dir='plots';%output folder for plots
if ~exist(fig_dir,'dir'), mkdir(fig_dir); end
fs=16;%font size
nR=size(runs,1);
%% load and compute metrics
for r=1:nR
    R{r}=load(runs{r,1},'n','N','Ts','t','x','q_des','dq_des','tau','tau_ref','b','xi','lambda','params'); %skip sol (holds handle to local function)
    S=R{r}; n=S.n; N=S.N; psi1=S.params.psi(1); Ts=S.Ts;
    tt=S.t(1:N); tt=tt(:)';                       %time grid (row)
    q=S.x(1:n,1:N); dq=S.x(n+1:2*n,1:N);           %states on grid
    e=q-S.q_des(:,1:N); de=dq-S.dq_des(:,1:N);     %tracking errors
    en=vecnorm(e,2,1)/psi1;                        %normalised error ||e||/psi_1
    tau=S.tau(:,1:N); tau_ref=S.tau_ref(:,1:N);
    dtau=vecnorm(tau-tau_ref,2,1);                 %torque deviation ||tau-tau_ref||
    tau_n=vecnorm(tau,2,1);
    %store time series for comparison plots
    TS{r}=struct('t',tt,'en',en,'dtau',dtau,'tau_n',tau_n);
    % --- metrics (comparable across controllers)
    M.max_e_norm(r,1)     = max(en);                 %max ||e||/psi_1 (reviewer R1.4)
    M.peak_tau_joint(r,1) = max(abs(tau(:)));        %peak joint torque [Nm] (reviewer R1.4)
    M.rms_dtau(r,1)       = sqrt(mean(dtau.^2));     %RMS ||u-u_ref|| [Nm] (reviewer R1.5)
    M.max_dtau(r,1)       = max(dtau);               %max ||u-u_ref|| [Nm]
end
%% table of metrics
baseline=2; %column used for normalisation: 1=proposed (opt. lambda), 2=lambda=1 (funnel), 3=PPC
names=matlab.lang.makeValidName(runs(:,3)');
Mv=cell2mat(struct2cell(M)')';                      %metrics x controllers
T_abs=array2table(Mv,'RowNames',fieldnames(M),'VariableNames',names);
T_rel=array2table(Mv./Mv(:,baseline),'RowNames',fieldnames(M),'VariableNames',names);
disp('Absolute values:'); disp(T_abs)
fprintf('Normalised to %s:\n',runs{baseline,3}); disp(T_rel)
writetable(T_abs,'Results/metrics.csv','WriteRowNames',true);
writetable(T_rel,'Results/metrics_normalised.csv','WriteRowNames',true);
%information each controller requires (reviewer R1.4)
Info=table(["y, dy/dt, y_ref, dy_ref/dt";"y, dy/dt, y_ref, dy_ref/dt";"y, dy/dt, y_ref"], ...
           ["none";"none";"none"], ...
           ["yes (any desired input u_ref)";"no";"no"], ...
           'VariableNames',{'measurements','model','secondary_objective'},'RowNames',runs(:,3));
disp(Info)
%% plots per controller
for r=1:nR
    S=R{r}; n=S.n; N=S.N; tt=S.t(1:N); suf=runs{r,2};
    % position
    figure
    plot(tt,S.x(1:n,1:N)','-'); hold on
    set(gca,'ColorOrderIndex',1)
    plot(tt,S.q_des(:,1:N)','--')
    xlabel('Time [s]'); ylabel('Joint Angles [rad]');
    legend(arrayfun(@(i) sprintf('q%d', i), 1:n, 'UniformOutput', false));
    set(gca, 'fontname','Arial','fontsize',fs)
    savefig_all(fig_dir,['Configuration',suf])
    % velocity
    figure
    plot(tt,S.x(n+1:2*n,1:N)'); hold on
    set(gca,'ColorOrderIndex',1)
    plot(tt,S.dq_des(:,1:N)','--');
    xlabel('Time [s]'); ylabel('Joint velocities [rad/s]');
    legend(arrayfun(@(i) sprintf('v%d', i), 1:n, 'UniformOutput', false));
    set(gca, 'fontname','Arial','fontsize',fs)
    savefig_all(fig_dir,['Velocity',suf])
    % torque
    figure; hold on
    plot(tt,S.tau(:,1:N)','linewidth',1)
    set(gca,'ColorOrderIndex',1)
    plot(tt,S.tau_ref(:,1:N)',':','linewidth',0.5)
    xlabel('Time [s]'); ylabel('Torque [Nm]');
    legend(arrayfun(@(i) sprintf('u%d', i), 1:n, 'UniformOutput', false));
    set(gca, 'fontname','Arial','fontsize',fs)
    savefig_all(fig_dir,['Torque',suf])
    % normalised tracking error with funnel boundary
    figure
    plot(tt,TS{r}.en,'-'); hold on
    plot([0,max(tt)],[1,1],'k--')
    xlabel('Time [s]'); ylabel('||y-y_{ref}||/\psi_1');
    ylim([0,1.1])
    set(gca, 'fontname','Arial','fontsize',fs)
    savefig_all(fig_dir,['Error',suf])
    % lambda (only proposed with optimised lambda)
    if S.params.funnel && S.params.CBF
        figure
        plot(tt,log10(S.lambda(1:N)))
        xlabel('Time [s]'); ylabel('log_{10}(\lambda)');
        set(gca, 'fontname','Arial','fontsize',fs)
        savefig_all(fig_dir,['Lambda',suf])
    end
end
%% comparison plots (all controllers in one figure)
lst={'-','--','-.'};
figure; hold on
for r=1:nR, plot(TS{r}.t,TS{r}.en,lst{r},'linewidth',1.2); end
plot([0,max(TS{1}.t)],[1,1],'k:')
xlabel('Time [s]'); ylabel('||y-y_{ref}||/\psi_1'); ylim([0,1.1])
legend([runs(:,3);{'funnel boundary'}],'location','best')
set(gca, 'fontname','Arial','fontsize',fs)
savefig_all(fig_dir,'Comparison_Error')
figure; hold on
for r=1:nR, plot(TS{r}.t,TS{r}.dtau,lst{r},'linewidth',1.2); end
xlabel('Time [s]'); ylabel('||u-u_{ref}|| [Nm]');
legend(runs(:,3),'location','best')
set(gca, 'fontname','Arial','fontsize',fs)
savefig_all(fig_dir,'Comparison_TorqueDeviation')
figure; hold on
for r=1:nR, plot(TS{r}.t,TS{r}.tau_n,lst{r},'linewidth',1.2); end
xlabel('Time [s]'); ylabel('||u|| [Nm]');
legend(runs(:,3),'location','best')
set(gca, 'fontname','Arial','fontsize',fs)
savefig_all(fig_dir,'Comparison_TorqueNorm')
%%
function savefig_all(fig_dir,name)
%save current figure as eps (paper) and png (quick look / response)
print(fullfile(fig_dir,name),'-depsc')
print(fullfile(fig_dir,name),'-dpng','-r200')
end
