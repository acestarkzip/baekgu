# ruff: noqa: F401,F403,F405,F811
"""7) Hard-stop stress at 2.94 N·m stall (hand beam formulas, no impact, layer adhesion or fatigue)."""
from body import *
tau=2940.
r=(12.6+20.3)/2; F=tau/r; x0,x1=HUB0+1.3,59.2; arm=(x0+x1)/2-46.8
print('thigh: force %.0f N | post %.1f MPa (across layers) | tooth %.1f MPa (in layers)'%(F,F*arm*6/((20.4-12.6)*POST**2),F*(r-11.6)*6/((x1-x0)*TOOTH**2)))
for n,z,b,h in(('hip out / top beam',19.8,TOP_B,12.0),('hip in / bottom beam',38.2,BOT_B,12.0)):
    F=tau/z; w=16.0 if 'top' in n else 14.0
    print('%s: force %.0f N | beam side bending %.1f MPa'%(n,F,F*70/4*6/(h*w**2)))
q=pose(.35,-1.2);print('knee: force at the web about %.0f N, web 14 x 10 mm: %.1f MPa'%(2940/15,2940/15*6*6/(14*100)))
F=35.0;print('foot load 35 N (assumed, about 1.5 x body weight on one leg): outer plate to inner plate, both beams %.1f MPa'%(F*77/70*70*6/(2*12*14**2)+F*70*6/(2*14*12**2)))
