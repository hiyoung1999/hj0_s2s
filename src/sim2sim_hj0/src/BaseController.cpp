/*
 * @Author: JameScottX jun_wencui@126.com
 * @Date: 2024-12-19 13:09:22
 * @LastEditors: JameScottX jun_wencui@126.com
 * @LastEditTime: 2025-05-27 13:58:01
 * @FilePath: /src/ehr_ros2_controller/prime_locomotion/src/BaseController.cpp
 * @Description: 这是默认设置,请设置`customMade`, 打开koroFileHeader查看配置 进行设置: https://github.com/OBKoro1/koro1FileHeader/wiki/%E9%85%8D%E7%BD%AE
 */
/**
 * @file BaseController.cpp
 * @author Junwen Cui / JameScottX (jun_wencui@126.com)
 * @brief 
 * @version 0.1
 * @date 2023-05-11
 * 
 * @copyright Copyright (c) 2023
 * 
 */
#include "BaseController.h"

namespace controller{

BaseController::BaseController(uint32_t dim, double _toggle_peroid_, uint32_t type) : 
            Dim(dim), toggle_peroid_(_toggle_peroid_), Type(type)
{
    this->toggle_t_ = 0.0f;
    assert(toggle_peroid_ >= 0.0);
    assert(dim > 0);
    this->q.resize(dim);this->q.setZero(dim);
    this->v.resize(dim);this->v.setZero(dim);
    this->tau.resize(dim);this->tau.setZero(dim);

    this->q_out.resize(dim);this->q_out.setZero(dim);
    this->v_out.resize(dim);this->v_out.setZero(dim);
    this->a_out.resize(dim);this->a_out.setZero(dim);

    this->q_out_last.resize(dim);this->q_out_last.setZero(dim);

    this->tau_out.resize(dim);this->tau_out.setZero(dim);
    this->tau_out_fake.resize(dim);this->tau_out_fake.setZero(dim);

    this->q_last.resize(dim);this->q_last.setZero(dim);
    this->v_last.resize(dim);this->v_last.setZero(dim);
    this->tau_last.resize(dim);this->tau_last.setZero(dim);

    this->kp.resize(dim);this->kp.setZero(dim);
    this->kd.resize(dim);this->kd.setOnes(dim);             // safe

    this->q0.resize(dim);this->q0.setZero(dim);
    this->v0.resize(dim);this->v0.setZero(dim);
    this->tau0.resize(dim);this->tau0.setZero(dim);

    this->q1.resize(dim);this->q1.setZero(dim);
    this->v1.resize(dim);this->v1.setZero(dim);
    this->tau1.resize(dim);this->tau1.setZero(dim);
}

BaseController::~BaseController(){}

void BaseController::toggleController(std::shared_ptr<BaseController> last_base_ctl){
    // Controller switching gets the previous controller state

    if(last_base_ctl->Type == this->Type){      // now controller is same with last controller
        return;
    }
    assert(this->Dim == last_base_ctl->Dim);
    this->q0 = last_base_ctl->q_out;
    this->v0 = last_base_ctl->v_out;
    this->tau0 = last_base_ctl->tau_out;
    this->toggle_t_ = 0.0;
}

double BaseController::excessController(double &dt_){
    // controller transition
    this->toggle_t_ += dt_;
    if(toggle_t_ > toggle_peroid_){
        toggle_t_ = toggle_peroid_;
        return 1.0f;
    }
    double ratio = toggle_t_ / (toggle_peroid_ + 1e-10);
    this->q_out = this->q0 * (1-ratio) + this->q_out * ratio;
    this->v_out = this->v0 * (1-ratio) + this->v_out * ratio;
    this->tau_out = this->tau0 * (1-ratio) + this->tau_out * ratio;
    return ratio;
}

}



