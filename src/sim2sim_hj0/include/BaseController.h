/**
 * @file BaseController.h
 * @author Junwen Cui / JameScottX (jun_wencui@126.com)
 * @brief 
 * @version 0.1
 * @date 2023-04-30
 * 
 * @copyright Copyright (c) 2023
 * 
 */
#pragma once 

#include <stdio.h>
#include <stdlib.h>
#include <iostream>
#include <string>
#include <vector>
#include <cmath>
#include <memory>
#include <assert.h>
#include <unistd.h>
#include <mutex>
#include <Eigen/Core>
#include <Eigen/Dense>

#define IF_PROCESS_FLAG_IS_TRUE(n,m) if(n==m)
#define IF_PROCESS_FLAG_END(n,m)     (n=m)     

namespace controller{

using scalar_t = double; 
using vector_t = Eigen::Matrix<scalar_t, Eigen::Dynamic, 1>;
using matrix_t = Eigen::Matrix<scalar_t, Eigen::Dynamic, Eigen::Dynamic>;

//  Trigger controller switching based on state
enum CONTROL_TYPE{
    Nothing_ = 0x00,
    Stand_ = 0x01,
    Walk_,
    Ready_,
    Kine_,
    Still_,
    QuadStandQP,
    QuadWalkQP,
    QuadKine2QP,
    QuadWalkRL,
    // Walk_LIPQP,
    HumanoidStandQP,
    HumanoidWalkQP,
    HumanoidWalkHMapQP,
    HumanoidDSWalkHMapQP,
    HumanoidDSWalk2HMapQP,
    HumanoidKine2QP,

};

enum PLANNER_TYPE{
    No_Planner = 0x00,
    Still_Planner = 0x01,
    HumanoidWalk_Planner,
    HumanoidStand_Planner,

};

enum {
    DONE_NO = 0x00,
    DONE_L1 = 0x01,
    DONE_L2,
    DONE_L3
};

class BaseController
{
private:
    /* data */
public:
    BaseController(uint32_t dim, double _toggle_peroid_, uint32_t type);
    ~BaseController();

    uint32_t Dim;                   // dimensions base + control joint

    vector_t q;                     // generalized position
    vector_t v;                     // generalized velocity
    vector_t tau;                   // generalized torque

    vector_t q_out;                 // desired generalized position
    vector_t v_out;                 // desired generalized velocity
    vector_t a_out;                 // desired generalized acceleration
    vector_t tau_out;               // desired generalized torque or force 
    vector_t tau_out_fake;          // fake desired generalized torque or force 

    vector_t q_out_last;            // last desired generalized position

    vector_t q_incident;            // incident generalized position
    vector_t v_incident;            // incident generalized velocity
    vector_t tau_incident;          // incident generalized torque or force 
    vector_t q_incident_out;        // some unnecessary states, such as ee position
    vector_t v_incident_out;        // some unnecessary states, such as ee velocity
    vector_t tau_incident_out;      // some unnecessary states, such as ee torque or force

    vector_t q_last;                // last generalized position 
    vector_t v_last;                // last generalized velocity 
    vector_t tau_last;              // last generalized torque 

    vector_t kp;
    vector_t kd;
    
    vector_t acc_kp;
    vector_t acc_kd;

    vector_t kp_incident;
    vector_t kd_incident;
    
    /// @brief toggle controller 
    /// @param tar_base_ctl 
    void toggleController(std::shared_ptr<BaseController> tar_base_ctl);
    
    /// @brief control transition
    /// @param dt time step
    /// @return transition ratio
    double excessController(double &dt_);
    
    // must use this function before ctl_loop
    virtual void ctl_ahead_refresh(double dt_){
        std::cout << "\033[31m[Error] No Controller Ahead Refresh!\033[0m" <<std::endl;
    };
    virtual void ctl_init(){
        std::cout << "\033[31m[Error] No Controller Init!\033[0m" <<std::endl;
    };
    virtual void ctl_loop(double dt_){
        std::cout << "\033[31m[Error] No Controller Loop!\033[0m" <<std::endl;
        usleep(500000);
    };

    void internal_init(){
        this->next_ctl = nullptr;                       // Incase the next controller return to its next controller 
        this->next_controller_activated = true;
        this->next_controller_transition_time = 0.0f;
    }
    
    void internal_update_ahead_loop(double dt_){
        this->q_out_last = this->q_out;
    }

    virtual std::pair<bool, std::shared_ptr<BaseController>> activateNextController(std::shared_ptr<BaseController> next_ctl){
        if(next_ctl->Type != this->Type){      
            this->next_ctl = next_ctl;
        }
        return {this->next_controller_activated, this->next_ctl};
    }

    bool next_controller_activated = true;              // if the next controller is activated 
    scalar_t next_controller_transition_time = 0.0f;    // the transition time of the next controller
    std::shared_ptr<BaseController> next_ctl = nullptr; // the next controller
    std::string Name = "";                              // controller name 
    uint32_t Type = CONTROL_TYPE::Nothing_;             // controller type
    scalar_t timer = 0.0f;                              // the controller timer 
    std::mutex mtx_reconfigure;                         // safe insurance for reconfigure control parameters
    uint32_t done = DONE_NO;                            // controller flag 

protected:
    // start of transition state
    vector_t q0;
    vector_t v0;
    vector_t tau0;
    // end of transition state
    vector_t q1;
    vector_t v1;
    vector_t tau1;
    
    double toggle_t_ = 0.0f;                            // toggle time 
    double toggle_peroid_ = 0.0f;                       // toggle transition peroid
};

using BasePlanner = BaseController;

}






