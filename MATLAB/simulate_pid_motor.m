
% Closed-loop motor simulation; all parameters are illustrative.
clear; clc; close all;
dt=0.05; t=(0:dt:12)'; N=numel(t);
ref=800*ones(N,1); ref(t>=2)=1200; ref(t>=6)=900; ref(t>=10)=0;
loadRPM=140*double(t>=4 & t<5);
rpm=zeros(N,1); duty=rpm; fault=rpm;
Kp=0.0012; Ki=0.003; Kd=0.00005; tau=0.35; maxRPM=1800;
I=0; prev=0; count=0; a=exp(-dt/tau);
for k=1:N
    e=ref(k)-rpm(k); d=(e-prev)/dt; prev=e;
    candidate=I+e*dt;
    raw=Kp*e+Ki*candidate+Kd*d;
    if (raw>=0 && raw<=1) || (raw>1 && e<0) || (raw<0 && e>0)
        I=candidate;
    end
    duty(k)=min(1,max(0,Kp*e+Ki*I+Kd*d));
    if ref(k)==0, duty(k)=0; I=0; end
    if k==1 || ref(k)~=ref(k-1), count=0; end
    if ref(k)>0 && abs(e)>100, count=count+1; else, count=0; end
    fault(k)=count*dt>=0.5;
    if k<N
        rpm(k+1)=max(0,a*rpm(k)+(1-a)*(maxRPM*duty(k)-loadRPM(k)));
    end
end
out=fullfile(fileparts(mfilename('fullpath')),'..','results');
if ~exist(out,'dir'), mkdir(out); end
T=table(t,ref,rpm,duty,loadRPM,fault,'VariableNames',{'Time_s','Target_RPM','Speed_RPM','PWM_duty','Load_equivalent_RPM','Tracking_warning'});
writetable(T,fullfile(out,'motor_response.csv'));
f=figure; plot(t,ref,'--',t,rpm,'LineWidth',1.5); grid on; xlabel('Time (s)'); ylabel('Speed (RPM)'); legend('Setpoint','Model response'); title('Simulated closed-loop speed response'); saveas(f,fullfile(out,'motor_speed_response.png'));
f=figure; plot(t,duty*100,'LineWidth',1.5); grid on; xlabel('Time (s)'); ylabel('PWM duty (%)'); title('Simulated controller output'); saveas(f,fullfile(out,'pwm_response.png'));
