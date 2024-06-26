#include "fire_control_package/fire_control_node.hpp"

namespace rm
{
    struct bullet_params
    {
        const double s_yaw_offset = 0.0;
        const double s_pitch_offset = 0.0;

        const double d_yaw_offset_[4]  ={0.0, 0.0, 0.0, 0.0};
        const double d_pitch_offset_[4]={0.0, 0.0, 0.0, 0.0};
    }BULLET_PARAMS_;
    void FireControlNode::addOffsetParamsForHero(double & yaw, double & pitch, const double & dtheta, const double & distance)
    {
        double distance_ = distance;
        distance_=(distance_<4)?4:distance_;//for protection
        if(distance_<4||(std::fabs(dtheta)<0.1))
        {
            yaw+=deg2rad(BULLET_PARAMS_.s_yaw_offset);
            pitch+=deg2rad(BULLET_PARAMS_.s_pitch_offset);
        }
        else
        {
            distance_=(distance_>8)?8:distance_;
            double flag = (dtheta<0)?1:-1;
            yaw+=  deg2rad(BULLET_PARAMS_.s_yaw_offset    +  flag*BULLET_PARAMS_.d_yaw_offset_[((int)(distance_-5))]);
            pitch+=deg2rad(BULLET_PARAMS_.s_pitch_offset  +  flag*BULLET_PARAMS_.d_yaw_offset_[((int)(distance_-5))]);
        }
        
        /**
        *
        等效于下方代码
        if(distance<4)
        {
            yaw+=deg2rad(BULLET_PARAMS_.s_yaw_offset);
            pitch+=deg2rad(BULLET_PARAMS_.s_pitch_offset);
        }
        else if(distance<5)
        {
            if(dtheta<0)
            {
                yaw+=deg2rad(BULLET_PARAMS_.s_yaw_offset+BULLET_PARAMS_.d_yaw_offset_1);
                pitch+=deg2rad(BULLET_PARAMS_.s_pitch_offset);
            }
            else if(dtheta>0)
            {
                yaw+=deg2rad(BULLET_PARAMS_.s_yaw_offset-BULLET_PARAMS_.d_yaw_offset_1);
                pitch+=deg2rad(BULLET_PARAMS_.s_pitch_offset);
            }
            else
            {
                yaw+=deg2rad(BULLET_PARAMS_.s_yaw_offset);
                pitch+=deg2rad(BULLET_PARAMS_.s_pitch_offset);
            }
        }
        else if(distance<6)
        {
            if(dtheta<0)
            {
                yaw+=deg2rad(BULLET_PARAMS_.s_yaw_offset+BULLET_PARAMS_.d_yaw_offset_2);
                pitch+=deg2rad(BULLET_PARAMS_.s_pitch_offset);
            }
            else if(dtheta>0)
            {
                yaw+=deg2rad(BULLET_PARAMS_.s_yaw_offset-BULLET_PARAMS_.d_yaw_offset_2);
                pitch+=deg2rad(BULLET_PARAMS_.s_pitch_offset);
            }
            else
            {
                yaw+=deg2rad(BULLET_PARAMS_.s_yaw_offset);
                pitch+=deg2rad(BULLET_PARAMS_.s_pitch_offset);
            }
        }
        else if(distance<7)
        {
            if(dtheta<0)
            {
                yaw+=deg2rad(BULLET_PARAMS_.s_yaw_offset+BULLET_PARAMS_.d_yaw_offset_3);
                pitch+=deg2rad(BULLET_PARAMS_.s_pitch_offset);
            }
            else if(dtheta>0)
            {
                yaw+=deg2rad(BULLET_PARAMS_.s_yaw_offset-BULLET_PARAMS_.d_yaw_offset_3);
                pitch+=deg2rad(BULLET_PARAMS_.s_pitch_offset);
            }
            else
            {
                yaw+=deg2rad(BULLET_PARAMS_.s_yaw_offset);
                pitch+=deg2rad(BULLET_PARAMS_.s_pitch_offset);
            }
        }
        else if(distance<8)
        {
            if(dtheta<0)
            {
                yaw+=deg2rad(BULLET_PARAMS_.s_yaw_offset+BULLET_PARAMS_.d_yaw_offset_4);
                pitch+=deg2rad(BULLET_PARAMS_.s_pitch_offset);
            }
            else if(dtheta>0)
            {
                yaw+=deg2rad(BULLET_PARAMS_.s_yaw_offset-BULLET_PARAMS_.d_yaw_offset_4);
                pitch+=deg2rad(BULLET_PARAMS_.s_pitch_offset);
            }
            else
            {
                yaw+=deg2rad(BULLET_PARAMS_.s_yaw_offset);
                pitch+=deg2rad(BULLET_PARAMS_.s_pitch_offset);
            }
        }
        */
    }
}