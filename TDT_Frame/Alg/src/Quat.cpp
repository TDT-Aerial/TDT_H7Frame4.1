#include "Quat.h"



Quaternion Euler2Quat(const Euler_Ang ang)
{
   
    Quaternion qx = Quaternion(cos(ang.x/2),sin(ang.x/2),0,0);
    Quaternion qy = Quaternion(cos(ang.y/2),0,sin(ang.y/2),0);
    Quaternion qz = Quaternion(cos(ang.z/2),0,0,sin(ang.z/2));
    
    return qz*qy*qx;

}
Euler_Ang Quat2Euler(const Quaternion q)
{
    Euler_Ang euler;

    euler.x = atan2(2 * (q.getW() * q.getX() + q.getY() * q.getZ()), 1 - 2 * (q.getX() * q.getX() + q.getY() * q.getY()));
    euler.y = asin(2 * (q.getW() * q.getY() - q.getZ() * q.getX()));
    euler.z = atan2(2 * (q.getW() * q.getZ() + q.getX() * q.getY()), 1 - 2 * (q.getY() * q.getY() + q.getZ() * q.getZ()));

    return euler;
}
Quaternion QuatCoorTrans(Quaternion q, Euler_Ang ang)
{
	Quaternion q_trans = Euler2Quat(ang);
	Quaternion _q_trans = ~q_trans;
	q = q_trans*q*_q_trans;
    return q;
}

Euler_Ang EulerCoorTrans(Euler_Ang ang, Euler_Ang coor_ang)
{
    Quaternion q1, q2;
    q1 = Euler2Quat(ang);
    q2 = QuatCoorTrans(q1, coor_ang);
    Euler_Ang euler = Quat2Euler(q2);
    return euler;
}