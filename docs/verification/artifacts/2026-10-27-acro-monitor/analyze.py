from pathlib import Path
import json
import numpy as np
from pyulog import ULog
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
root=Path(__file__).resolve().parent
u=ULog(str(root/'flight-snapshot.ulg'),message_name_filter_list=['manual_control_setpoint','vehicle_rates_setpoint','vehicle_angular_velocity','vehicle_torque_setpoint','rate_ctrl_status','actuator_motors','control_allocator_status','vehicle_local_position'])
a,b=216.984,224.58
fig,axes=plt.subplots(4,1,figsize=(11,10),sharex=True)
summary={'source':'/home/lazzzy/.ros/log/2026-10-27-08-03-47-468282-lazzy-1115291','window_px4_s':[a,b],'signals':{}}
for name,keys,axis,scale in [('manual_control_setpoint',['roll','pitch','yaw'],0,1),('vehicle_rates_setpoint',['roll','pitch','yaw'],1,180/np.pi),('vehicle_angular_velocity',['xyz[0]','xyz[1]','xyz[2]'],1,180/np.pi),('vehicle_torque_setpoint',['xyz[0]'],2,1),('rate_ctrl_status',['rollspeed_integ'],2,1),('actuator_motors',[f'control[{i}]' for i in range(4)],3,1)]:
 d=u.get_dataset(name).data;t=d['timestamp']/1e6;s=(t>=a)&(t<=b)
 for k in keys:
  x=d[k][s]*scale
  axes[axis].plot(t[s],x,label=name+'/'+k,linewidth=1,linestyle='--' if name=='vehicle_rates_setpoint' else '-')
  summary['signals'][name+'/'+k]={'min':float(x.min()),'mean':float(x.mean()),'max':float(x.max())}
for ax,label in zip(axes,['Stick input','Body rate (deg/s)','Normalized torque / integral','Motor command (0-1)']):
 ax.set_ylabel(label);ax.grid(alpha=.25);ax.legend(fontsize=7,loc='upper right')
axes[-1].set_xlabel('PX4 time (s)')
fig.suptitle('Acro: centered sticks, zero rate target, roll motion persists')
fig.tight_layout();fig.savefig(root/'centered-roll.png',dpi=150)
(root/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
# Late-window ranges show whether the response has actually settled.
d=u.get_dataset('vehicle_angular_velocity').data
for l,r in [(217,219),(219,221),(221,223),(223,224.58),(245,255),(255,265),(265,270)]:
 s=(d['timestamp']>=l*1e6)&(d['timestamp']<=r*1e6)
 x=d['xyz[0]'][s]*180/np.pi
 print(l,r,'roll min/mean/max',np.round([min(x),np.mean(x),max(x)],3))
