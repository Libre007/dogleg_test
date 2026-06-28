
#ifndef BAER_TrajectoryParameters_H
#define BAER_TrajectoryParameters_H


#include "EthercatSlaveBase.h"
#include "ethercat.h"

#define MAX_N_F 200

class TrajectoryParameters{
public:

    std::vector<double>coefficient;
    std::vector<double>params;
    // uint16_t nbTrajSamples; 0
    // uint16_t max_traj_it; 1
    // float caractFreq; 2
    // double caractPuls; 3
    // uint32_t n_f; 4
    // double t_i; 5
    // double t_f; 6
    // uint16_t nDof; 7
    void get_way_point(std::vector<double>& way_point, double t)
    {
        way_point.clear();
        double qi, aij, bij, cojt, sojt;
        uint32_t n_f = params[4];
        double caractPuls = params[3];
        for(int i=0;i<params[7];i++)
        {   
            qi = 0;
            for(int j = 0;j<n_f;++j)
            {
                aij = coefficient[2*n_f*i+j];
                bij = coefficient[2*n_f*i+n_f+j];
                cojt = cos(caractPuls*(j+1)*t);
                sojt = sin(caractPuls*(j+1)*t);
                qi += aij/(caractPuls*(j+1))*sojt-bij/(caractPuls*(j+1))*cojt;       
            }
            way_point.push_back(qi);
        }
    }
};

#endif 
