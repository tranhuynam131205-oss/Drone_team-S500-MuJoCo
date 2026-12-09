#include "pid.h"

void PID_Init(Pid_t *pid, double KP, double KI, double KD, double Out_max, double Out_min, double Intergal_max, double Intergal_min){
    pid->Kp = KP;
    pid->Ki = KI;
    pid->Kd = KD;

    pid->intergal = 0.0;
    pid->prev_error = 0.0;

    pid->intergal_max = Intergal_max;
    pid->intergal_min = Intergal_min;
    pid->out_max = Out_max;
    pid->out_min = Out_min;
}

double PID_Func(Pid_t *pid, double setpoint, double pos, double dt){
    double error = setpoint - pos;
    pid->intergal += error*dt;
    if(pid->intergal > pid->intergal_max) pid->intergal = pid->intergal_max;
    if(pid->intergal < pid->intergal_min) pid->intergal = pid->intergal_min;

    double derivative = (error - pid->prev_error)/dt;

    double output = pid->Kp*error + pid->Ki*pid->intergal + pid->Kd*derivative;
    if(output > pid->out_max) output = pid->out_max;
    if(output < pid->out_min) output = pid->out_min;

    pid->prev_error = error;

    return output;
}