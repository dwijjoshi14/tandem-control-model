#!/usr/bin/env python3
"""Regenerate the animated simulation figure from the committed run data."""
import pathlib
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
ROOT=pathlib.Path(__file__).resolve().parent.parent
plt.rcParams.update({"figure.facecolor":"#111318","axes.facecolor":"#111318","text.color":"#f2f2f2","axes.edgecolor":"#555","axes.labelcolor":"#f2f2f2","xtick.color":"#bbb","ytick.color":"#bbb","font.size":10})
RED="#e63946"; TEAL="#2ec4b6"; AMBER="#f4a261"; SKY="#6cb4ee"
def save(fig,update,frames,out,fps=12):
    anim=FuncAnimation(fig,update,frames=frames,interval=1000//fps)
    out.parent.mkdir(parents=True,exist_ok=True)
    anim.save(out,writer=PillowWriter(fps=fps)); print("wrote",out)
def idx(n,frames): return max(2,int(n*(frames+1)/FRAMES))
FRAMES=44

import sys
sys.path.insert(0,str(ROOT))
from model.control import CascadeGains,CascadeLoop
from model.plant import load_params
# Same 0.2 rad step the figures use; trace fields come from model.control.Sample.
loop=CascadeLoop()
trace=[]
trace=loop.run(0.2,0.6)
t=[s.t_s if hasattr(s,"t_s") else s.time_s for s in trace]
theta=[s.theta_rad for s in trace]
fig,ax=plt.subplots(figsize=(8,3.6))
fig.suptitle("Cascade control model simulation: 0.2 rad position step")
ax.grid(alpha=.25); ax.set(xlabel="time (s)",ylabel="joint angle (rad)",xlim=(min(t),max(t)),ylim=(0,max(theta)*1.15))
ax.axhline(0.2,color=SKY,ls="--",lw=1.2); ax.text(max(t)*0.7,0.205,"0.2 rad step",color=SKY)
line,=ax.plot([],[],color=RED,lw=2)
def update(f):
    i=idx(len(t),f); line.set_data(t[:i],theta[:i]); return line,
save(fig,update,FRAMES,ROOT/"docs/figures/simulation.gif")
