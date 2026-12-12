
"""Python reference implementation of the MATLAB simulation."""
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
out=Path(__file__).resolve().parent/'results'; out.mkdir(exist_ok=True)
dt=.05; t=np.arange(241)*dt; ref=np.select([t>=10,t>=6,t>=2],[0,900,1200],default=800); load=140*((t>=4)&(t<5)); rpm=np.zeros(len(t)); duty=rpm.copy(); fault=rpm.copy(); I=prev=0.; count=0; a=np.exp(-dt/.35)
for k in range(len(t)):
    e=ref[k]-rpm[k]; d=(e-prev)/dt; prev=e; candidate=I+e*dt; raw=.0012*e+.003*candidate+.00005*d
    if 0<=raw<=1 or (raw>1 and e<0) or (raw<0 and e>0): I=candidate
    duty[k]=np.clip(.0012*e+.003*I+.00005*d,0,1)
    if ref[k]==0: duty[k]=I=0
    if k==0 or ref[k]!=ref[k-1]: count=0
    count=count+1 if ref[k]>0 and abs(e)>100 else 0
    fault[k]=count*dt>=.5
    if k+1<len(t): rpm[k+1]=max(0,a*rpm[k]+(1-a)*(1800*duty[k]-load[k]))
assert np.all((duty>=0)&(duty<=1)) and np.all(duty[t>=10]==0) and np.isfinite(rpm).all()
np.savetxt(out/'motor_response.csv',np.column_stack([t,ref,rpm,duty,load,fault]),delimiter=',',header='Time_s,Target_RPM,Speed_RPM,PWM_duty,Load_equivalent_RPM,Tracking_warning',comments='',fmt='%.6f')
for name,series,ylabel,title in [('motor_speed_response',[(ref,'Setpoint','--'),(rpm,'Model response','-')],'Speed (RPM)','Simulated closed-loop speed response'),('pwm_response',[(100*duty,'PWM duty','-')],'PWM duty (%)','Simulated controller output')]:
    plt.figure(figsize=(9,4));
    for y,label,style in series: plt.plot(t,y,style,label=label)
    plt.xlabel('Time (s)'); plt.ylabel(ylabel); plt.title(title); plt.grid(alpha=.3); plt.legend(); plt.tight_layout(); plt.savefig(out/(name+'.png'),dpi=150); plt.close()
print('Checks passed. Final speed:',rpm[-1], 'RPM; maximum speed:',rpm.max())
