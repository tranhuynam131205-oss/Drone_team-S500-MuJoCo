#ifndef _PID_
#define _PID_

typedef struct{
    double Kp, Ki, Kd;

    double intergal; // Khâu I
    double prev_error; //Khau D

    double intergal_max, intergal_min;
    double out_max, out_min;
}Pid_t;

void PID_Init(Pid_t *pid, double KP, double KI, double KD, double Out_max, double Out_min, double intergal_max, double intergal_min);
double PID_Func(Pid_t *pid, double setpoint, double pos, double dt);


#endif
