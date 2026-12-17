//
// Created by unimage on 2026/9/21.
//

#include "gimbal_ctrl.h"                                 //dv
#include "icm45686.h"                               //dv
#include <Eigen/Geometry>                           //dv
#include "math.h"
#include "as5048a.h"
#include "motor_ctrl.h"

using namespace Eigen;                              //dv

static float Ts = 0.0005;                            //dv
static float kp_mahony = 0.005;                              //dv
static float kp_omega = 120;
static Vector3f g_direc = {1,0,0};           //dv

float q[4] = {1,0,0,0};

float for_test[3] = {0,0,0};

Quaternionf q_est = Quaternionf::Identity();        //dv

typedef struct {
    float k;
    float y_1delay;
}lpf_handle_t;
lpf_handle_t omega_pitch_fbk_lpf_handler = {.k=0.1373,.y_1delay=0.0};
lpf_handle_t omega_pitch_err_lpf_handler = {.k=0.1373,.y_1delay=0.0};
lpf_handle_t omega_roll_fbk_lpf_handler = {.k=0.7992,.y_1delay=0.0};
lpf_handle_t omega_roll_err_lpf_handler = {.k=0.7992,.y_1delay=0.0};
lpf_handle_t omega_yaw_fbk_lpf_handler = {.k=0.1373,.y_1delay=0.0};
lpf_handle_t omega_yaw_err_lpf_handler = {.k=0.1373,.y_1delay=0.0};
lpf_handle_t d_pitch_lpf_handler = {.k=0.984534960996653,.y_1delay=0.0};
lpf_handle_t d_roll_lpf_handler = {.k=0.984534960996653,.y_1delay=0.0};

float lpf(lpf_handle_t* h,float raw);

Matrix3f skew(Vector3f vec);

void mahony(void) {                                                                         //dv
    static Quaternionf q_est_prev = Quaternionf::Identity();                                //dv
    Vector3f accel = {accel_x, accel_y, accel_z};                                           //dv
    Vector3f omega_err = kp_mahony*(q_est.conjugate().toRotationMatrix()*g_direc).cross(accel);    //dv

    Vector3f tmp = q_est.conjugate().toRotationMatrix()*g_direc;

    Vector3f omega = {(gyro_x - gyro_x_bias),(gyro_y - gyro_y_bias),(gyro_z - gyro_z_bias)};;                                              //dv
    Vector3f omega_ = omega - omega_err;                                                    //dv
    Quaternionf q_tmp = q_est_prev*Quaternionf{0,omega_};                                //dv
    q_est.coeffs() = q_est_prev.coeffs() + 0.5*Ts*q_tmp.coeffs();                           //dv
    q_est = q_est.normalized();                                                             //dv
    q_est_prev = q_est;                                                                     //dv


    q[0] = q_est.w();                                                                       //dv
    q[1] = q_est.x();                                                                       //dv
    q[2] = q_est.y();                                                                       //dv
    q[3] = q_est.z();                                                                       //dv
}

void att_ctrl(void) {
    Quaternionf q_cmd = Quaternionf::Identity();                                            //dv

    /// 给定姿态指令
    // static float t = 0;
    // t = t + 0.0005f;
    // float angle = M_PI/16*sin(2*2*M_PI*t);
    // Vector3f axis = {1,1,1};
    // q_cmd = {cosf(angle/2),sinf(angle/2)*axis.x(),sinf(angle/2)*axis.y(),sinf(angle/2)*axis.z()};

    Vector3f gyro = {gyro_x - gyro_x_bias,gyro_y - gyro_y_bias,gyro_z - gyro_z_bias,};
    Quaternionf q_err = q_est.inverse()*q_cmd;                                              //dv
    Vector3f omega_cmd = kp_omega*copysign(1,q_err.w())\
                  *Vector3f{q_err.coeffs().x(),q_err.coeffs().y(),q_err.coeffs().z()};      //dv
    float roll = roll_chanel.angle_mech;                                                   //dv
    float pitch = pitch_chanel.angle_mech;                                                 //dv

// 运动参数
    static Vector3f w1 = {
        0.999909411768904,
        0.012754763458978,
        0.004299333095926,
    };
    static Vector3f w2 = {
        0.017877812282425,
        -0.999830714077123,
        -0.004350519052245,
    };
    static Vector3f w3 = {
        -0.000692455990382,
        -0.000013062811396,
        0.999999760167003,
    };

    Matrix3f R23 = Matrix3f::Identity() + sinf(pitch)*skew(w3) + (1-cosf(pitch))*skew(w3)*skew(w3);
    Matrix3f R12 = Matrix3f::Identity() + sinf(roll)*skew(w2) + (1-cosf(roll))*skew(w2)*skew(w2);

//
    float d_pitch_filted = lpf(&d_pitch_lpf_handler,d_pitch);
    float d_roll_filted = lpf(&d_roll_lpf_handler,d_roll);


// pitch通道
    float omega_c_pitch = 700;                                                             //dv
    float beta1_pitch = 2*omega_c_pitch;                                                          //dv
    float beta2_pitch = omega_c_pitch*omega_c_pitch;                                                   //dv
    Matrix2f A_obsv_pitch = Matrix2f::Zero();                                                     //dv
    A_obsv_pitch <<                                                                               //dv
        -beta1_pitch,  1,                                                                         //dv
        -beta2_pitch,  0;                                                                         //dv


    Vector3f omega_err = omega_cmd - gyro;
    float omega_err_pitch_ = w3.dot(omega_err);
    float omega_fbk_pitch_ = w3.dot(gyro);

    float omega_fbk_pitch = lpf(&omega_pitch_fbk_lpf_handler,omega_fbk_pitch_);
    float omega_err_pitch = lpf(&omega_pitch_err_lpf_handler,omega_err_pitch_);


    // Vector3f gyro = {(gyro_x-gyro_x_bias),(gyro_y-gyro_y_bias),(gyro_z-gyro_z_bias)};
    //
    // float omega_fbk_pitch = lpf(&omega_pitch_fbk_lpf_handler,gyro.z());
    // float omega_err_pitch = lpf(&omega_pitch_err_lpf_handler,-gyro.z());

    static Vector2f z_pitch_prev = {0,0};                                                     //dv
    static float iq_cmd_pitch_prev = 0;                                                           //dv
    float b_pitch = 3000.1f;                                                               //dv
    Vector2f z_pitch = z_pitch_prev + Ts*(A_obsv_pitch*z_pitch_prev + \
        Vector2f{b_pitch*iq_cmd_pitch_prev + beta1_pitch*omega_fbk_pitch,beta2_pitch*omega_fbk_pitch});             //dv
    float kp_pitch = 1000;                                                                          //dv
    float iq_cmd_pitch = (kp_pitch*omega_err_pitch - z_pitch.y())/b_pitch;                                        //dv
    z_pitch_prev = z_pitch;
    if ( abs(iq_cmd_pitch) >= 1.8426f ) {
        if (iq_cmd_pitch > 0) {
            iq_cmd_pitch = 1.8426f;
        }else {
            iq_cmd_pitch = -1.8426f;
        }
    }
    iq_cmd_pitch_prev = iq_cmd_pitch;


// roll通道
    float omega_c_roll = 500;                                                             //dv
    float beta1_roll = 2*omega_c_roll;                                                         //dv
    float beta2_roll = omega_c_roll*omega_c_roll;                                                   //dv
    Matrix2f A_obsv_roll = Matrix2f::Zero();                                                     //dv
    A_obsv_roll <<                                                                               //dv
        -beta1_roll,  1,                                                                         //dv
        -beta2_roll,  0;                                                                         //dv


    Vector3f tmp = -d_pitch_filted*R23*w3;
    float omega_fbk_roll_ = w2.dot(R23*gyro + tmp);
    float omega_err_roll_ = w2.dot(R23*omega_err);

    float omega_fbk_roll = lpf(&omega_roll_fbk_lpf_handler,omega_fbk_roll_);
    float omega_err_roll = lpf(&omega_roll_err_lpf_handler,omega_err_roll_);

    static Vector2f z_roll_prev = {0,0};                                                     //dv
    static float iq_cmd_roll_prev = 0;                                                           //dv
    float b_roll = 900.9392f;                                                               //dv
    Vector2f z_roll = z_roll_prev + Ts*(A_obsv_roll*z_roll_prev + \
        Vector2f{b_roll*iq_cmd_roll_prev + beta1_roll*omega_fbk_roll,beta2_roll*omega_fbk_roll});             //dv
    float kp_roll = 300;                                                                          //dv
    float iq_cmd_roll = (kp_roll*omega_err_roll - z_roll.y())/b_roll;                                        //dv
    z_roll_prev = z_roll;
    if ( abs(iq_cmd_roll) >= 1.8426f ) {
        if (iq_cmd_roll > 0) {
            iq_cmd_roll = 1.8426f;
        }else {
            iq_cmd_roll = -1.8426f;
        }
    }
    iq_cmd_roll_prev = iq_cmd_roll;

// yaw通道
    float omega_c_yaw = 500;                                                             //dv
    float beta1_yaw = 2*omega_c_yaw;                                                         //dv
    float beta2_yaw = omega_c_yaw*omega_c_yaw;                                                   //dv
    Matrix2f A_obsv_yaw = Matrix2f::Zero();                                                     //dv
    A_obsv_yaw <<                                                                               //dv
        -beta1_yaw,  1,                                                                         //dv
        -beta2_yaw,  0;                                                                         //dv

    tmp = -d_pitch_filted*R12*R23*w3-d_roll_filted*R12*w2;
    float omega_fbk_yaw_ = w1.dot(R12*R23*gyro + tmp);
    float omega_err_yaw_ = w1.dot(R12*R23*omega_err);

    float omega_fbk_yaw = lpf(&omega_yaw_fbk_lpf_handler,omega_fbk_yaw_);
    float omega_err_yaw = lpf(&omega_yaw_err_lpf_handler,omega_err_yaw_);

    static Vector2f z_yaw_prev = {0,0};                                                     //dv
    static float iq_cmd_yaw_prev = 0;                                                           //dv
    float b_yaw = 600.f;                                                               //dv
    Vector2f z_yaw = z_yaw_prev + Ts*(A_obsv_yaw*z_yaw_prev + \
        Vector2f{b_yaw*iq_cmd_yaw_prev + beta1_yaw*omega_fbk_yaw,beta2_yaw*omega_fbk_yaw});             //dv
    float kp_yaw = 300;                                                                          //dv
    float iq_cmd_yaw = (kp_yaw*omega_err_yaw - z_yaw.y())/b_yaw;                                        //dv
    z_yaw_prev = z_yaw;
    if ( abs(iq_cmd_yaw) >= 1.8426f ) {
        if (iq_cmd_yaw > 0) {
            iq_cmd_yaw = 1.8426f;
        }else {
            iq_cmd_yaw = -1.8426f;
        }
    }
    iq_cmd_yaw_prev = iq_cmd_yaw;


    static float spd_err_intg_pitch = 0;                                                    //dv
    static float spd_err_intg_roll = 0;                                                     //dv
    static float spd_err_intg_yaw = 0;                                                      //dv
    spd_err_intg_pitch = spd_err_intg_pitch + Ts*omega_err_pitch;                               //dv
    spd_err_intg_roll = spd_err_intg_roll + Ts*omega_err_roll;                                 //dv
    spd_err_intg_yaw = spd_err_intg_yaw + Ts*omega_err_yaw;                                   //dv
    yaw_chanel.curr_2r_cmd_ext.d = 0;                                                       //dv
    // yaw_chanel.curr_2r_cmd_ext.q = yaw_chanel.kp_spd*omega_err_yaw + yaw_chanel.ki_spd*spd_err_intg_yaw;
    yaw_chanel.curr_2r_cmd_ext.q = iq_cmd_yaw;
    // yaw_chanel.curr_2r_cmd_ext.q = 0;
    roll_chanel.curr_2r_cmd_ext.d = 0;
    // roll_chanel.curr_2r_cmd_ext.q = (roll_chanel.kp_spd*omega_err_roll + roll_chanel.ki_spd*spd_err_intg_roll);
    roll_chanel.curr_2r_cmd_ext.q = iq_cmd_roll;
    // roll_chanel.curr_2r_cmd_ext.q = 0;
    pitch_chanel.curr_2r_cmd_ext.d = 0;
    // pitch_chanel.curr_2r_cmd_ext.q = (pitch_chanel.kp_spd*omega_err_pitch + pitch_chanel.ki_spd*spd_err_intg_pitch);
    pitch_chanel.curr_2r_cmd_ext.q = iq_cmd_pitch;
    // pitch_chanel.curr_2r_cmd_ext.q = 0;


    //计算失准角
    float angle_err = 0;
    Vector3f vec = {q_err.x(),q_err.y(),q_err.z()};
    angle_err = 2*asin(vec.norm())*180/M_PI;

    for_test[0] = angle_err;
    for_test[1] = omega_fbk_roll;
    for_test[2] = omega_fbk_yaw;
}

float lpf(lpf_handle_t* h,float raw) {
    float filted = h->k*h->y_1delay + (1 - h->k)*raw;
    h->y_1delay = filted;
    return filted;
}

Matrix3f skew(Vector3f vec) {
    Matrix3f skew;
    skew <<
        0,      -vec.z(),    vec.y(),
        vec.z(),    0,      -vec.x(),
        -vec.y(), vec.x(),       0;
    return skew;
}