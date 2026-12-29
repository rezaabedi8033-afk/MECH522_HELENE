import numpy as np
import mujoco as mj

# Load the robot and the path from the notebook
spec=mj.MjSpec.from_file('HELENE.xml')
path=np.loadtxt('HELENE_path.csv', delimiter=',')
t=path[:,0]
P=path[:,1:4]
q_path=path[:,4:10]

# Write the joint angles as q = q0 + a1*(cos(w*t)-1) + a2*(cos(2*w*t)-1) + ...
w=np.pi/16
c=np.array([np.cos(n*w*t)-1 for n in range(1,81)]).T
a=np.linalg.lstsq(c, q_path-q_path[0])[0]

# Each cosine is a mass on a spring
for n in range(1,81):
    mass=spec.worldbody.add_body(name='c%d' % n)
    mass.add_geom(size=[0.001,0,0], mass=1000, group=4)
    mass.add_joint(name='c%d' % n, type=mj.mjtJoint.mjJNT_SLIDE, axis=[1,0,0],
                   stiffness=1000*(n*w)**2, springref=-1, group=4)

for i in range(6):
    # Start at the first point of the path
    joint=spec.joint('J%d' % (i+1))
    joint.ref=q_path[0,i]*180/np.pi
    joint.parent.alt.euler[2]+=q_path[0,i]*180/np.pi

    # Keep each joint angle equal to its sum of cosines
    q=spec.add_tendon(name='q%d' % (i+1))
    q.wrap_joint('J%d' % (i+1), 1)
    for n in range(1,81):
        q.wrap_joint('c%d' % n, -a[n-1,i])
    spec.add_equality(type=mj.mjtEq.mjEQ_TENDON, name1='q%d' % (i+1),
                      solref=[0.004,1], solimp=[0.9999,0.9999,0.001,0.5,2])

# Mark the path
for i in range(321):
    spec.site('path%03d' % i).pos=P[i]

# Write the file for the MuJoCo app
spec.comment='HELENE for the MuJoCo app, written by make_app.py'
spec.compile()
with open('HELENE_app.xml','w') as file:
    file.write(spec.to_xml())
