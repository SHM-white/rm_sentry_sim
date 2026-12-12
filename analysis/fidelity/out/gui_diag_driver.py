import sys, os, time, json
from pathlib import Path
sys.path.insert(0, '/home/shm-white/rm_sentry_sim/sim')
import run_hil
from hw_bridge import CanImuHwBridge
from telemetry import TelemetryPublisher
from visualizer import SentryVisualizer
import numpy as np
stats = {'feedback_interval_ms': [], 'loop_interval_ms': [], 'render_ms': []}
last = {}; window = {'feedback_gap_ms':0., 'loop_gap_ms':0., 'render_ms':0.}
load_ms = float(os.environ.get('HIL_DIAG_LOAD_MS', '0'))
original_poll = CanImuHwBridge.poll_can_commands
original_feedback = CanImuHwBridge.publish_feedback_500hz
original_render = SentryVisualizer.render
original_publish = TelemetryPublisher.publish
count = 0

def mark(name):
 now=time.monotonic()
 if name in last:
  dt=(now-last[name])*1000
  stats[name+'_interval_ms'].append(dt)
  window[name+'_gap_ms']=max(window[name+'_gap_ms'],dt)
 last[name]=now

def poll(self):
 global count
 count+=1
 if load_ms and count%33==0:time.sleep(load_ms/1000)
 mark('loop')
 return original_poll(self)

def feedback(self):
 mark('feedback')
 return original_feedback(self)

def render(self,*args,**kwargs):
 t=time.monotonic()
 result=original_render(self,*args,**kwargs)
 dt=(time.monotonic()-t)*1000
 stats['render_ms'].append(dt);window['render_ms']=max(window['render_ms'],dt)
 return result

def publish(self,record):
 record.update(window)
 record['wall_lag_ms']=record['sim_wall_ms']-1000*record['t']
 original_publish(self,record)
 for k in window:window[k]=0.
CanImuHwBridge.poll_can_commands=poll
CanImuHwBridge.publish_feedback_500hz=feedback
SentryVisualizer.render=render
TelemetryPublisher.publish=publish
try:
 run_hil.main()
finally:
 p=Path(sys.argv[sys.argv.index('--log-csv')+1]).with_suffix('.timing.json')
 p.write_text(json.dumps({k:dict(count=len(v), p50=float(np.percentile(v,50)),p99=float(np.percentile(v,99)),max=max(v),less_1ms=sum(x<1 for x in v),over_4ms=sum(x>4 for x in v),over_20ms=sum(x>20 for x in v)) for k,v in stats.items() if v},indent=2)+'\n')
