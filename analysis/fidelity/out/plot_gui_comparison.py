"""Plot saved measurements only; no simulation or retry logic."""
from pathlib import Path
import csv
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
out=Path(__file__).resolve().parent
fig,axes=plt.subplots(3,3,figsize=(14,9),sharex='col')
groups=[('Before: headless',[('gui_diag_before_headless_789','#777777','wall clock')]),('Before: viewer + panel + logs',[('gui_diag_before_viewer_789','#ce6546','wall clock')]),('After: shared simulation clock',[('gui_accept_headless_789','#2674ad','headless'),('gui_accept_viewer_789','#de8429','GUI + 6 ms / 33 steps')])]
for col,(title,runs) in enumerate(groups):
 for name,color,label in runs:
  with (out/(name+'.csv')).open() as stream:rows=list(csv.DictReader(stream))
  d={k:np.array([float(r[k]) for r in rows]) for k in ('t','small_yaw_rel','big_yaw_vel','chassis_wz','sim_wall_ms')}
  t=d['t'];delta=d['small_yaw_rel'];v=d['big_yaw_vel']+d['chassis_wz'];lag=np.maximum(0,d['sim_wall_ms']/1000-t)
  for row,y in enumerate((delta,v,lag)):
   axes[row,col].plot(t,y,color=color,label=label,linewidth=1.1,alpha=.85,linestyle='--' if 'viewer' in name and col==2 else '-')
 axes[0,col].axhline(.888874,color='#318c52',linestyle=':',label='usable L +0.8889')
 axes[0,col].axhline(-.231301,color='#a76a2c',linestyle=':',label='usable R -0.2313')
 axes[0,col].set_ylim(-.30,1.0);axes[0,col].set_title(title);axes[2,col].set_xlabel('Simulation time (s)')
 axes[0,col].legend(fontsize=8,loc='upper left');axes[2,col].set_ylim(bottom=0)
 for row in range(3):axes[row,col].grid(alpha=.25)
for ax,label in zip(axes[:,0],('Physical delta (rad)','Big Yaw world rate (rad/s)','Host lag (s)')):ax.set_ylabel(label)
fig.suptitle('Same firmware and preset all, seed 789; host delay no longer changes the control trajectory')
fig.tight_layout();fig.savefig(out/'gui_timing_comparison.png',dpi=150)
