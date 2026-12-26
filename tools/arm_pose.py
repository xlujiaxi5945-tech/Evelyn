def rotate(vx, vz, angle):
   
    import math
    cos_angle = math.cos(angle)
    sin_angle = math.sin(angle)
    
    x = vx * cos_angle + vz * sin_angle
    z = -vx * sin_angle + vz * cos_angle
    
    return x,z

def suction_pose(q2,q3,q4):
    x2,z2= rotate(0.024,0.128,q2)
    x3,z3= rotate(0.124,0,q3+q2)
    x4,z4= rotate(0.120,0,q4+q3+q2)
    pitch=q2+q3+q4
    x=x2+x3+x4+0.227
    z=z2+z3+z4+0.3195
    return x, z, pitch
    
def q2q3q4(x2,z2,x4,z):
    import math
    z4=z+0.120+0.005
    l1=math.hypot(0.024,0.128)
    l2=0.124
    d=math.hypot(x4-x2,z4-z2)
    cos_q3=(d*d-l1*l1-l2*l2)/(2*l1*l2)
    a0=math.atan2(0.128,0.024)
    q3=math.acos(cos_q3)-a0
  
    a=l1+l2*math.cos(q3)
    b=l2*math.sin(q3)
    phi=math.atan2(b,a)
    psi=math.atan2(z4-z2,x4-x2)
    beta1=psi-phi
    q2=a0-beta1

    q4=math.pi/2-q2-q3
    return q2,q3,q4

if __name__ == "__main__":
    print(suction_pose(0, 0, 0))