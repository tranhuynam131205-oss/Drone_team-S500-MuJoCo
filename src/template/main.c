/* main.c - template skeleton for MuJoCo 3.14
   (based on mujoco/sample/basic.cc, adapted from MuJoCo 2.0 course template) */
#include <mujoco/mujoco.h>
#include <GLFW/glfw3.h>

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "pid.h"

/* ================================== 1. THAM SỐ ================================== */
typedef struct {
    /* ==================== Khối lượng ===================== */
    double mass_body_drone;              /* kg */
    double mass_propeller;               /* kg */
    double mass_all;                     /* kg */
    double g;                            /* m/s^2 ~ 9.81 */

    /* ==================== Kích thước ===================== */
    double length_arm;                   /* m */

    /* ==================== Hằng số động lực học ===================== */
    double Kf;                           /* N/(rad/s)^2 */
    double Km;                           /* N·m/N   (Q = km·F) */

    /* ==================== Momen quán tính ===================== */
    double Ixx, Iyy, Izz;                /* kg·m^2 */

    /* ==================== Giới hạn ===================== */
    double f_max;                        /* N :lực đẩy tối đa một cánh */
    double w_max;                        /* rad/s :tốc độ quay tối đa */
    double max_tilt;                     /* rad :giới hạn góc nghiêng đặt */

    double dt;                           /* = m->opt.timestep, KHÔNG hard-code  s */
}Params_t;

/* ================================== 2. TRẠNG THÁI ================================ */
typedef struct {
    /* ==================== Hệ quy chiếu World ===================== */
    double pos_world[3];                 /* m :tọa độ thế giới [x,y,z] */
    double vel_world[3];                 /* m/s :vận tốc thế giới [vx,vy,vz] */

    /* ==================== Hệ quy chiếu drone ===================== */
    double w_body[3];                    /* rad/s :vận tốc góc drone [p, q, r] */
    double acc_body[3];                  /* m/s^2 :gia tốc drone [ax, ay, az] */

    /* ==================== Góc Euler ===================== */
    double euler_body[3];                /* rad :góc Euler drone [roll, pitch, yaw] */

}Drone_state_t;

/* ================================== 3. SETPOINT ================================ */
typedef struct {
    double pos_setpoint_world[3];                 /* m :tọa độ thế giới [x,y,z] */
    double vel_setpoint_world[3];                 /* m/s :vận tốc thế giới [vx,vy,vz] */
    double acc_setpoint_world[3];                 /* m/s^2 :gia tốc thế giới [ax,ay,az] */
    double yaw_setpoint;                          /* rad :góc yaw setpoint */
    double yaw_rate_setpoint;                     /* rad/s :tốc độ yaw setpoint */
}Setpoint_t;

/* ================================== 4. Control_out ================================ */
typedef struct {
    double T;                                     /* N :tổng lực đẩy */
    double F[4];                                  /* N :lực đẩy từng cánh */
    double torque_body[3];                        /* N·m :momen quay  [roll, pitch, yaw] */
    double w_bldc[4];                             /* rad/s :tốc độ quay từng cánh */
    double roll_cmd, pitch_cmd, yaw_cmd;          /* rad :góc nghiêng đặt [roll, pitch, yaw] */
}Controlout_t;

/* ================================== 5. Controller ================================ */
typedef struct {
    Pid_t pid_pos[3];                               /* PID giữ vị trí [x,y,z]  (ra gia tốc mong muốn) */
    Pid_t pid_attitude[3];                          /* PID giữ góc nghiêng [roll, pitch, yaw] (ra momen quay mong muốn) */

}Controller_t;

/* ================================== 6. Helix ================================ */
typedef struct {
    double R;      /* bán kính, m        */
    double w;      /* tốc độ góc, rad/s  */
    double h0;     /* độ cao đầu, m      */
    double vz;     /* tốc độ lên, m/s    */
    double t0;     /* thời điểm bắt đầu  */
    double T;      /* thêm: tổng thời gian chạy, s */
}Helix_t;


/* MuJoCo data structures */
mjModel*   m = NULL;
mjData*    d = NULL;
mjvCamera  cam;
mjvOption  opt;
mjvScene   scn;
mjrContext con;
/*************************************************************************/
static int  g_adr_pos = -1, g_adr_vel = -1;
static int  g_adr_gyro = -1, g_adr_accel = -1;
Params_t params;
Drone_state_t drone_state;
static Controlout_t control_out;
static Setpoint_t setpoint;
static Controller_t controller;
static Helix_t helix = { 1.0, 1.0, 1.0, 0.2, -1.0, 30.0 }; 
static int manual_hold = 0;      /* 1 = điều khiển tay */
static int landing     = 0;      /* 1 = đang hạ cánh tự động */
static int motors_off  = 0;      /* 1 = đã tiếp đất, động cơ đã tắt */

/* ---- chế độ hoạt động ---- */
enum { MODE_IDLE = 0, MODE_HELIX = 1, MODE_MANUAL = 2 };
static int mode = MODE_IDLE;     /* 0 = chờ (động cơ tắt), 1 = helix, 2 = lái tay */
static double mode_t0 = 0.0;     /* thời điểm bắt đầu chế độ hiện tại */
/* ================= LOG CSV ================= */
static FILE* g_log  = NULL;
static long  g_log_n = 0;

/* ================= MÔ PHỎNG NHIỄU CẢM BIẾN ================= */
#define NOISE_ON   1          /* 0 = cảm biến lý tưởng, 1 = có nhiễu */
#define SIG_GYRO   0.0014     /* rad/s  ~0,08 °/s   (ICM-45686, BW 500 Hz)   */
#define SIG_ACC    0.022      /* m/s²   ~100 µg/√Hz                          */
#define SIG_GPS_P  0.002      /* m      sai số vị trí (mocap/GPS-RTK)        */
#define SIG_GPS_V  0.005      /* m/s    sai số vận tốc                       */
#define SIG_MAG    0.026      /* độ — nhiễu từ kế QMC5883L */
#define TAU_MAG    15.0       /* s   — hằng số thời gian bù từ kế */

/* Trôi gyro (bias) — không đổi theo thời gian, ~0,02–0,03 °/s mỗi trục */
static const double BIAS_GYRO[3] = { 3.5e-4, -2.6e-4, 5.2e-4 };

/* Nhiễu Gauss chuẩn, seed cố định => chạy lại cho kết quả y hệt */
static double rnd_gauss(void) {
    static unsigned long s = 88172645UL;
    double u1, u2;
    s ^= s << 13; s ^= s >> 7; s ^= s << 17;
    u1 = ((s >> 11) & 0xFFFFF) / 1048576.0;
    s ^= s << 13; s ^= s >> 7; s ^= s << 17;
    u2 = ((s >> 11) & 0xFFFFF) / 1048576.0;
    if (u1 < 1e-12) u1 = 1e-12;
    return sqrt(-2.0*log(u1)) * cos(6.283185307179586*u2);
}

/* ================= ĐỌC CẢM BIẾN ================= */
static void Sensor_read(void) {
  for(int i=0; i<3; i++) {
    drone_state.pos_world[i] = d->sensordata[g_adr_pos   + i];
    drone_state.vel_world[i] = d->sensordata[g_adr_vel   + i];
    drone_state.w_body[i]    = d->sensordata[g_adr_gyro  + i];
    drone_state.acc_body[i]  = d->sensordata[g_adr_accel + i];
  }
#if NOISE_ON
  for(int i=0; i<3; i++) {
    drone_state.pos_world[i] += SIG_GPS_P * rnd_gauss();
    drone_state.vel_world[i] += SIG_GPS_V * rnd_gauss();
    drone_state.w_body[i]    += BIAS_GYRO[i] + SIG_GYRO * rnd_gauss();
    drone_state.acc_body[i]  += SIG_ACC * rnd_gauss();
  }
#endif
}

/* ============ ƯỚC LƯỢNG GÓC: gyro + accel (bù trừ) ============ */
static void Attitude_estimate(void) {
    double ax = drone_state.acc_body[0];
    double ay = drone_state.acc_body[1];
    double az = drone_state.acc_body[2];
    
    /* GÓC TÍNH TỪ GIA TỐC KẾ*/
    double roll_acc = atan2(ay, az);
    double pitch_acc = atan2(-ax, sqrt(ay * ay + az * az));

    double roll  = drone_state.euler_body[0];
    double pitch = drone_state.euler_body[1];
    double yaw   = drone_state.euler_body[2];
    
    double S_roll  = sin(roll),   C_roll = cos(roll);
    double C_pitch = cos(pitch),  T_pitch = tan(pitch);

    /* Ma trận biến đổi vận tốc góc từ hệ thân sang hệ quán tính Wn_1 */
    // Euler_dot = Wn_1 * w_body
    double Wn_1[9]={ 1,     S_roll*T_pitch,     C_roll*T_pitch,
                     0,     C_roll,             -S_roll,
                     0,     S_roll/C_pitch,     C_roll/C_pitch };
    
    double Euler_dot[3];
    mju_mulMatVec3(Euler_dot, Wn_1, drone_state.w_body);
    
    /* GÓC TÍNH TỪ GYRO */
    double roll_gyro    = roll  + Euler_dot[0] * params.dt;
    double pitch_gyro   = pitch + Euler_dot[1] * params.dt;
    double yaw_gyro     = yaw   + Euler_dot[2] * params.dt;

     /* alpha = tau/(tau+dt): tau càng lớn càng tin gyro hơn accel */
     const double tau = 1.0; /* s */
     const double alpha = tau/(tau+params.dt);

    /* KẾT HỢP GYRO + ACCEL */
    drone_state.euler_body[0] = alpha * roll_gyro  + (1.0 - alpha) * roll_acc;
    drone_state.euler_body[1] = alpha * pitch_gyro + (1.0 - alpha) * pitch_acc;
    /* TỪ KẾ: hướng tuyệt đối = yaw thật từ quaternion + nhiễu (mô phỏng QMC5883L) */
    double qw = d->qpos[3], qx = d->qpos[4], qy = d->qpos[5], qz = d->qpos[6];
    double heading = atan2(2.0*(qw*qz + qx*qy), 1.0 - 2.0*(qy*qy + qz*qz)) + SIG_MAG * rnd_gauss();
    double alpha_m = TAU_MAG/(TAU_MAG + params.dt);
    drone_state.euler_body[2] = alpha_m * yaw_gyro + (1.0 - alpha_m) * heading;
}

/* ============ CẬP NHẬT LỆNH ĐIỀU KHIỂN ================= */
static void Control_update(void) {
    /* --- Gia tốc mong muốn 3 trục pt 29 --- */
     double d_x = PID_Func(&controller.pid_pos[0], setpoint.pos_setpoint_world[0], drone_state.pos_world[0], params.dt)
               - 8.0 * (drone_state.vel_world[0] - setpoint.vel_setpoint_world[0]) + setpoint.acc_setpoint_world[0];

    double d_y = PID_Func(&controller.pid_pos[1], setpoint.pos_setpoint_world[1], drone_state.pos_world[1], params.dt)
               - 8.0 * (drone_state.vel_world[1] - setpoint.vel_setpoint_world[1]) + setpoint.acc_setpoint_world[1];

    double d_z = PID_Func(&controller.pid_pos[2], setpoint.pos_setpoint_world[2], drone_state.pos_world[2], params.dt)
               - 5.0 * (drone_state.vel_world[2] - setpoint.vel_setpoint_world[2]) + setpoint.acc_setpoint_world[2];

    double roll     = drone_state.euler_body[0];
    double pitch    = drone_state.euler_body[1];
    double yaw      = drone_state.euler_body[2];

    /* --- pt (26): gia tốc -> góc đặt --- */
    double S_yaw = sin(yaw), C_yaw = cos(yaw);

    control_out.roll_cmd  = asin((d_x*S_yaw - d_y*C_yaw)/sqrt(pow(d_x,2)+pow(d_y,2)+pow(d_z + params.g,2)));
    control_out.pitch_cmd = atan((d_x*C_yaw + d_y*S_yaw)/(d_z + params.g));

    /* kẹp góc nghiêng */
    if (control_out.roll_cmd  >  params.max_tilt) control_out.roll_cmd  =  params.max_tilt;
    if (control_out.roll_cmd  < -params.max_tilt) control_out.roll_cmd  = -params.max_tilt;
    if (control_out.pitch_cmd >  params.max_tilt) control_out.pitch_cmd =  params.max_tilt;
    if (control_out.pitch_cmd < -params.max_tilt) control_out.pitch_cmd = -params.max_tilt;

    /* lực đẩy (pt 23) */
    control_out.T = (params.g + d_z)*params.mass_all  / (cos(roll)*cos(pitch));

    
    /* PID góc nghiêng: P theo sai số góc, D lấy trực tiếp từ gyro */
    double err[3] = {
        control_out.roll_cmd     - roll,
        control_out.pitch_cmd    - pitch,
        setpoint.yaw_setpoint    - yaw
    };
    double euler_dot_dot[3];
    for (int i = 0; i < 3; i++) {
        Pid_t* p = &controller.pid_attitude[i];
        double u = p->Kp * err[i] - p->Kd * drone_state.w_body[i];
        if (u >  200.0) u =  200.0;     /* giữ giới hạn như cũ */
        if (u < -200.0) u = -200.0;
        euler_dot_dot[i] = u;
    }

    /* Ma trận quán tính I drone */
    double I[9] = { params.Ixx,        0.0,            0.0,
                       0.0,         params.Iyy,        0.0,
                       0.0,            0.0,         params.Izz };

    /* Momen quay mong muốn = I * euler_dot_dot */
    mju_mulMatVec3(control_out.torque_body, I, euler_dot_dot);
    
}

/* ============ MIXER: TỪ LỰC + MOMENT RA TỐC ĐỘ CÁNH ============ */
static void Mixer(void) {
    double L  = params.length_arm;
    double T  = control_out.T;

    double tx = control_out.torque_body[0] / (4.0*L);
    double ty = control_out.torque_body[1] / (4.0*L);
    double tz = control_out.torque_body[2] / (4.0*params.Km);

    control_out.F[0] = T/4.0 - tx - ty + tz;
    control_out.F[1] = T/4.0 + tx + ty + tz;
    control_out.F[2] = T/4.0 - tx + ty - tz;
    control_out.F[3] = T/4.0 + tx - ty - tz;

    for(int i=0; i<4; i++) {
        if(control_out.F[i] < 0.0) control_out.F[i] = 0.0;
        if(control_out.F[i] > params.f_max) control_out.F[i] = params.f_max;
        /* Tốc độ quay cánh = sqrt(F/Kf) */
        control_out.w_bldc[i] = sqrt(control_out.F[i]/params.Kf);
    }
}

/* ============ ÁP DỤNG LỰC + MOMENT LÊN DRONE ============ */
static void Apply_forces(void) {
    int idd_Drone = mj_name2id(m, mjOBJ_BODY, "Drone");
    mjtNum* R_drone_in_world = d->xmat+ idd_Drone*9;  //  mjtNum* xmat;              // Cartesian orientation of body frame              (nbody x 9)

    double F_drone_in_world[3], M_drone_in_world[3];
    double F_local[3] = {0.0, 0.0, control_out.T};
    mju_mulMatVec3(F_drone_in_world, R_drone_in_world, F_local);
    mju_mulMatVec3(M_drone_in_world, R_drone_in_world, control_out.torque_body);

    /* Apply forces to the drone body */
    for(int i=0; i<3; i++) {
        d->xfrc_applied[idd_Drone*6 + i]     = F_drone_in_world[i];         /* Force */
        d->xfrc_applied[idd_Drone*6 + 3 + i] = M_drone_in_world[i];         /* Torque */
    }
    /* quay cánh quạt — chỉ để hiển thị, không ảnh hưởng động lực */
    static const double dir[4] = { -1.0, -1.0, +1.0, +1.0 };
    for (int i = 0; i < 4; i++) d->ctrl[i] = dir[i] * control_out.w_bldc[i];

}

/* ================= HELIX ================= */
static void Helix_update(const Helix_t* h, double t, Setpoint_t* sp) {
    int ended = (h->T > 0.0 && t >= h->T);
    if (ended) t = h->T;                    /* giữ điểm cuối */

    double wt = h->w * t;
    double S = sin(wt), C = cos(wt);

    sp->pos_setpoint_world[0] = h->R * S;
    sp->pos_setpoint_world[1] = h->R * C;
    sp->pos_setpoint_world[2] = h->h0 + h->vz * t;

    if (ended) {
        /* dừng hẳn: không còn vận tốc/gia tốc đặt */
        sp->vel_setpoint_world[0] = sp->vel_setpoint_world[1] = sp->vel_setpoint_world[2] = 0.0;
        sp->acc_setpoint_world[0] = sp->acc_setpoint_world[1] = sp->acc_setpoint_world[2] = 0.0;
        return;
    }

    sp->vel_setpoint_world[0] =  h->R * h->w * C;
    sp->vel_setpoint_world[1] = -h->R * h->w * S;
    sp->vel_setpoint_world[2] =  h->vz;

    sp->acc_setpoint_world[0] = -h->R * h->w * h->w * S;
    sp->acc_setpoint_world[1] = -h->R * h->w * h->w * C;
    sp->acc_setpoint_world[2] =  0.0;
}

/* ================= LOG ================= */
static void Log_open(const char* path)
{
    g_log = fopen(path, "w");
    if (!g_log) { printf("Khong mo duoc file log: %s\n", path); return; }
    g_log_n = 0;

    fprintf(g_log,
        "# model=S500_test.xml  mass=%.3f kg\n"
        "# helix R=%.2f w=%.2f h0=%.2f vz=%.2f T=%.1f\n"
        "# attitude Kp=%.0f Kd=%.0f | pos Kp=%.0f | z Kp=%.0f Ki=%.2f\n",
        params.mass_all, helix.R, helix.w, helix.h0, helix.vz, helix.T,
        controller.pid_attitude[0].Kp, controller.pid_attitude[0].Kd,
        controller.pid_pos[0].Kp,
        controller.pid_pos[2].Kp, controller.pid_pos[2].Ki);

    fprintf(g_log, "t;xd;yd;zd;x;y;z;vx;vy;vz;roll;pitch;yaw;"
                   "T;F1;F2;F3;F4;roll_cmd;pitch_cmd;roll_true;pitch_true;yaw_true\n");
    printf("Log: %s\n", path);
}

static void Log_sample(void)
{
    if (!g_log) return;

    /* goc Euler that, tinh tu quaternion trang thai cua MuJoCo (d->qpos[3..6]) */
    double qw = d->qpos[3], qx = d->qpos[4], qy = d->qpos[5], qz = d->qpos[6];
    double roll_true  = atan2(2.0*(qw*qx + qy*qz), 1.0 - 2.0*(qx*qx + qy*qy))*57.2958;
    double pitch_true = asin(fmax(-1.0, fmin(1.0, 2.0*(qw*qy - qz*qx))))*57.2958;
    double yaw_true   = atan2(2.0*(qw*qz + qx*qy), 1.0 - 2.0*(qy*qy + qz*qz))*57.2958;

    fprintf(g_log,
        "%.4f;%.4f;%.4f;%.4f;%.4f;%.4f;%.4f;%.3f;%.3f;%.3f;"
        "%.2f;%.2f;%.2f;%.2f;%.2f;%.2f;%.2f;%.2f;%.2f;%.2f;%.2f;%.2f;%.2f\n",
        d->time,
        setpoint.pos_setpoint_world[0], setpoint.pos_setpoint_world[1],
        setpoint.pos_setpoint_world[2],
        drone_state.pos_world[0], drone_state.pos_world[1], drone_state.pos_world[2],
        drone_state.vel_world[0], drone_state.vel_world[1], drone_state.vel_world[2],
        drone_state.euler_body[0]*57.2958, drone_state.euler_body[1]*57.2958,
        drone_state.euler_body[2]*57.2958,
        control_out.T,
        control_out.F[0], control_out.F[1], control_out.F[2], control_out.F[3],
        control_out.roll_cmd*57.2958, control_out.pitch_cmd*57.2958,
        roll_true, pitch_true, yaw_true);

    if (++g_log_n % 60 == 0) fflush(g_log);
}

static void Log_close(void)
{
    if (g_log) { fclose(g_log); g_log = NULL; printf("Da ghi %ld mau\n", g_log_n); }
}

/* Camera bam theo drone. */
static void cam_update(void) {
  cam.lookat[0] = d->sensordata[g_adr_pos + 0];
  cam.lookat[1] = d->sensordata[g_adr_pos + 1];
  cam.lookat[2] = d->sensordata[g_adr_pos + 2];
  if (cam.elevation > -5.0)  cam.elevation = -5.0;
  if (cam.elevation < -85.0) cam.elevation = -85.0;
}

/************************************************************************/
/* mouse interaction */
int    button_left = 0, button_middle = 0, button_right = 0;
double lastx = 0, lasty = 0;

/* Chuyển chế độ: reset mô phỏng, mở/đóng tệp log tương ứng. */
static void Mode_start(int newmode) {
    if (g_log) Log_close();

    mode = newmode;
    mode_t0 = d->time;               /* đồng hồ riêng của chế độ */
    landing = 0; motors_off = 0; manual_hold = 0;
    helix.t0 = -1.0;

    /* điểm đặt khởi xuất (0; R; h0) - trùng điểm bắt đầu quỹ đạo */
    setpoint.pos_setpoint_world[0] = 0.0;
    setpoint.pos_setpoint_world[1] = helix.R;
    setpoint.pos_setpoint_world[2] = helix.h0;
    for (int i = 0; i < 3; i++) {
        setpoint.vel_setpoint_world[i] = 0.0;
        setpoint.acc_setpoint_world[i] = 0.0;
        /* xoá trạng thái tích phân/đạo hàm để chế độ mới bắt đầu sạch */
        controller.pid_attitude[i].intergal   = 0.0;
        controller.pid_attitude[i].prev_error = 0.0;
        controller.pid_pos[i].intergal        = 0.0;
        controller.pid_pos[i].prev_error      = 0.0;
    }

    if (newmode == MODE_HELIX) {
        Log_open("../../data/flight_log.csv");
        printf(">> CHE DO HELIX: bat dau ghi flight_log.csv\n"); fflush(stdout);
    } else if (newmode == MODE_MANUAL) {
        Log_open("../../data/flight_log1.csv");
        printf(">> CHE DO TAY (WASD): bat dau ghi flight_log1.csv\n"); fflush(stdout);
    } else {
        printf(">> CHE DO CHO: dong co tat, khong ghi log\n"); fflush(stdout);
    }
}

/* keyboard callback */
void keyboard(GLFWwindow* window, int key, int scancode, int act, int mods) {
  /* ESC: thoat chuong trinh */
  if (act == GLFW_PRESS && key == GLFW_KEY_ESCAPE)
    glfwSetWindowShouldClose(window, GLFW_TRUE);

  /* backspace: ve che do cho */
  if (act == GLFW_PRESS && key == GLFW_KEY_BACKSPACE) {
    mj_resetData(m, d);              /* đưa drone về vị trí ban đầu trên sàn */
    mj_forward(m, d);
    Mode_start(MODE_IDLE);
  }
  /* H: che do bay bam quy dao helix (ghi flight_log.csv) */
  if (act == GLFW_PRESS && key == GLFW_KEY_H) {
    Mode_start(MODE_HELIX);
  }
  /* J: che do lai tay WASD (ghi flight_log1.csv) */
  if (act == GLFW_PRESS && key == GLFW_KEY_J) {
    Mode_start(MODE_MANUAL);
  }
  if(act == GLFW_PRESS || act == GLFW_REPEAT) {
    if (mode == MODE_MANUAL &&
        (key == GLFW_KEY_W || key == GLFW_KEY_S ||
         key == GLFW_KEY_A || key == GLFW_KEY_D)) {

            /* nếu đã tắt động cơ: nhấn W để cất cánh lại */
            if (motors_off && key == GLFW_KEY_W) {
                motors_off = 0;
                landing    = 0;
                setpoint.pos_setpoint_world[2] = 0.80;
                printf(">> Khoi dong lai dong co, cat canh\n");
            }
            manual_hold = 1;
            helix.t0 = -1.0;                       /* tắt quỹ đạo */

            /* xoá vận tốc/gia tốc đặt để không bị "kéo" theo quỹ đạo cũ */
            for (int i = 0; i < 3; i++) {
                setpoint.vel_setpoint_world[i] = 0.0;
                setpoint.acc_setpoint_world[i] = 0.0;
            }
        }
  }
  if (act == GLFW_PRESS && key == GLFW_KEY_R) {
      manual_hold = 0;
      helix.t0 = -1.0;
  }
}

/* mouse button callback */
void mouse_button(GLFWwindow* window, int button, int act, int mods) {
  /* update button state */
  button_left   = (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT)   == GLFW_PRESS);
  button_middle = (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS);
  button_right  = (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT)  == GLFW_PRESS);

  /* update mouse position */
  glfwGetCursorPos(window, &lastx, &lasty);
}

/* mouse move callback */
void mouse_move(GLFWwindow* window, double xpos, double ypos) {
  /* no buttons down: nothing to do */
  if (!button_left && !button_middle && !button_right) return;

  /* compute mouse displacement, save */
  double dx = xpos - lastx;
  double dy = ypos - lasty;
  lastx = xpos;
  lasty = ypos;

  /* get current window size */
  int width, height;
  glfwGetWindowSize(window, &width, &height);
  if (height <= 0) return;

  /* get shift key state */
  int shift = (glfwGetKey(window, GLFW_KEY_LEFT_SHIFT)  == GLFW_PRESS ||
               glfwGetKey(window, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS);

  /* determine action based on mouse button */
  mjtMouse action;
  if (button_right)      action = shift ? mjMOUSE_MOVE_H   : mjMOUSE_MOVE_V;
  else if (button_left)  action = shift ? mjMOUSE_ROTATE_H : mjMOUSE_ROTATE_V;
  else                   action = mjMOUSE_ZOOM;

  /* move camera */
  mjv_moveCamera(m, action, dx / height, dy / height, &cam);
}

/* scroll callback */
void scroll(GLFWwindow* window, double xoffset, double yoffset) {
  /* emulate vertical mouse motion = 5% of window height */
  mjv_moveCamera(m, mjMOUSE_ZOOM, 0, -0.05 * yoffset, &cam);
}

/* main function */
int main(int argc, const char** argv) {
  char filename[] = "../../models/S500_test.xml";
  char error[1000] = "Could not load model";

  /* load and compile model */
  if (argc >= 2)
    m = mj_loadXML(argv[1], NULL, error, 1000);
  else
    m = mj_loadXML(filename, NULL, error, 1000);
  if (!m) { printf("Load model error: %s\n", error); return 1; }

  /* make data */
  d = mj_makeData(m);
  mj_forward(m, d);

  /* init GLFW */
  if (!glfwInit()) { printf("Could not initialize GLFW\n"); return 1; }

  /* create window, make OpenGL context current, request v-sync */
  GLFWwindow* window = glfwCreateWindow(1244, 700, "Template", NULL, NULL);
  if (!window) { glfwTerminate(); return 1; }
  glfwMakeContextCurrent(window);
  glfwSwapInterval(1);

  /* initialize visualization data structures */
  mjv_defaultCamera(&cam);
  mjv_defaultOption(&opt);
  mjv_defaultScene(&scn);
  mjr_defaultContext(&con);

  /* create scene and context */
  mjv_makeScene(m, &scn, 2000);
  mjr_makeContext(m, &con, mjFONTSCALE_150);

  /* install GLFW mouse and keyboard callbacks */
  glfwSetKeyCallback(window, keyboard);
  glfwSetCursorPosCallback(window, mouse_move);
  glfwSetMouseButtonCallback(window, mouse_button);
  glfwSetScrollCallback(window, scroll);

  /* ============ REMOTE + CAMERA (thiết bị ngoài) ============ */
  int id_pos   = mj_name2id(m, mjOBJ_SENSOR, "gps_pos");
  int id_vel   = mj_name2id(m, mjOBJ_SENSOR, "gps_vel");
  int id_gyro  = mj_name2id(m, mjOBJ_SENSOR, "imu_gyro");
  int id_accel = mj_name2id(m, mjOBJ_SENSOR, "imu_accel");
  if (id_pos < 0 || id_vel < 0 || id_gyro < 0 || id_accel < 0) {
    printf("Khong tim thay day du sensor trong XML\n");
    return 1;
  }
  g_adr_pos   = m->sensor_adr[id_pos];
  g_adr_vel   = m->sensor_adr[id_vel];
  g_adr_gyro  = m->sensor_adr[id_gyro];
  g_adr_accel = m->sensor_adr[id_accel];

  cam.type = mjCAMERA_FREE;
  cam.distance = 1.6;
  cam.azimuth = 90.0;
  cam.elevation = -25.0;
  /* ============ end REMOTE + CAMERA ============ */

  /*******************************  My code ********************************************************/
  params = (Params_t) {

    .mass_body_drone = 1.416,                                                            /* kg */
    .mass_propeller = 0.011,                                                             /* kg */
    .mass_all = params.mass_body_drone + 4.0*params.mass_propeller,                     /* kg */
    .g = 9.81,                                                                           /* m/s^2 ~ 9.81 */

    .length_arm = 0.176,                 /* m */

    .Kf = 1.58e-5,                       /* N/(rad/s)^2 */
    .Km = 1.63e-2,                       /* N·m/N   (Q = km·F) */

    .Ixx = 0.0115,                       /* kg·m^2 */
    .Iyy = 0.0112,                       /* kg·m^2 */
    .Izz = 0.0127,                       /* kg·m^2 */

    .f_max = 8.0,                        /* N :lực đẩy tối đa một cánh */
    .w_max = 900.0,                      /* rad/s :tốc độ quay tối đa */
    .max_tilt = 0.25,                    /* rad :giới hạn góc nghiêng đặt */

    .dt = m->opt.timestep                /* s */
  };
  params.mass_all = params.mass_body_drone + 4.0*params.mass_propeller;
  
  PID_Init(&controller.pid_attitude[0], 400.0, 0.0, 40.0, 200.0, -200.0, 0.0, 0.0);     /* roll */
  PID_Init(&controller.pid_attitude[1], 400.0, 0.0, 40.0, 200.0, -200.0, 0.0, 0.0);     /* pitch */
  PID_Init(&controller.pid_attitude[2],  60.0, 0.0, 10.0, 200.0, -200.0, 0.0, 0.0);     /* yaw */

  /* PID giữ vị trí [x,y,z] */
  setpoint.pos_setpoint_world[0] = 0.0;        /* R·sin(0) */
  setpoint.pos_setpoint_world[1] = helix.R;    /* R·cos(0) */
  setpoint.pos_setpoint_world[2] = helix.h0;
  setpoint.yaw_setpoint = 0.0;

  PID_Init(&controller.pid_pos[0], 16.0, 0.0, 0.0, 3.0, -3.0, 0.0, 0.0);     /* x */
  PID_Init(&controller.pid_pos[1], 16.0, 0.0, 0.0, 3.0, -3.0, 0.0, 0.0);     /* y */
  PID_Init(&controller.pid_pos[2], 10.0, 0.2, 0.0, 5.0, -5.0, 2.0, -2.0);    /* z */

  Mode_start(MODE_IDLE);        /* khởi động ở CHẾ ĐỘ CHỜ: động cơ tắt, không ghi log */
  /* end of my code*/
  
  /* main loop */
  while (!glfwWindowShouldClose(window)) {
    /* advance interactive simulation for 1/60 sec */
    mjtNum simstart = d->time;

    /* --- nhan lenh tu tay cam (remote) --- */

    while (d->time - simstart < 1.0 / 60.0) {
      mj_step(m, d);


      /* ==========================================================
         TODO: Ở đây là nơi bạn sẽ viết code điều khiển drone 
         ========================================================== */
        Sensor_read();
        Attitude_estimate();
        if (mode != MODE_IDLE) Control_update();   /* chờ: không điều khiển, tránh windup */
        Mixer();
        if (mode == MODE_IDLE || motors_off) {
            control_out.T = 0.0;
            control_out.torque_body[0] = control_out.torque_body[1] = control_out.torque_body[2] = 0.0;
            for (int i = 0; i < 4; i++) {
                control_out.F[i] = 0.0;
                control_out.w_bldc[i] = 0.0;
            }
        }
        Apply_forces();
        /* ========================================================== */
        static int tick = 0;
        if (++tick % 5 == 0) Log_sample();
        /* ========================================================== */
        if (mode == MODE_HELIX) {
            double tm = d->time - mode_t0;             /* thời gian trong chế độ */
            if (tm > 3.0) {                            /* giữ điểm xuất phát 3 s */
                if (helix.t0 < 0) helix.t0 = d->time;
                Helix_update(&helix, d->time - helix.t0, &setpoint);
            }
            if (tm > 40.0 && g_log) {                  /* hết 40 s: ngừng ghi */
                Log_close();
                printf(">> Het 40 s - ngung ghi log, drone giu diem cuoi\n"); fflush(stdout);
            }
        } else if (mode == MODE_MANUAL) {
            const double v_man = 0.6;              /* m/s */
            int s_press = (glfwGetKey(window, GLFW_KEY_S) == GLFW_PRESS);
            if (!landing) {
                if (glfwGetKey(window, GLFW_KEY_W) == GLFW_PRESS) setpoint.pos_setpoint_world[2] += v_man * params.dt;
                if (s_press) setpoint.pos_setpoint_world[2] -= v_man * params.dt;
                if (glfwGetKey(window, GLFW_KEY_A) == GLFW_PRESS) setpoint.pos_setpoint_world[1] += v_man * params.dt;
                if (glfwGetKey(window, GLFW_KEY_D) == GLFW_PRESS) setpoint.pos_setpoint_world[1] -= v_man * params.dt;
            }

            /* giữ S khi điểm đặt đã chạm đáy an toàn -> bắt đầu hạ cánh */
            if (!landing && !motors_off &&
                setpoint.pos_setpoint_world[2] <= 0.30 + 1e-6 && s_press) {
                landing = 1;
                printf(">> Bat dau ha canh\n");
            }

            /* chặn biên (bỏ chặn dưới khi đang hạ cánh) */
            if (!landing) {
                if (setpoint.pos_setpoint_world[2] < 0.30) setpoint.pos_setpoint_world[2] = 0.30;
            } else if (!motors_off) {
                setpoint.pos_setpoint_world[2] -= 0.15 * params.dt;      /* hạ chậm 0,15 m/s */
                if (setpoint.pos_setpoint_world[2] < 0.200) setpoint.pos_setpoint_world[2] = 0.200;
                /* đã ép xuống sàn và gần như đứng yên -> tắt động cơ */
                if (setpoint.pos_setpoint_world[2] <= 0.2005 &&
                    fabs(drone_state.vel_world[2]) < 0.10 &&
                    drone_state.pos_world[2] < 0.32) {
                    motors_off = 1;
                    printf(">> Ha canh\n");
                }
            }
            if (setpoint.pos_setpoint_world[2] > 6.00) setpoint.pos_setpoint_world[2] = 6.00;
            if (setpoint.pos_setpoint_world[1] < -2.5) setpoint.pos_setpoint_world[1] = -2.5;
            if (setpoint.pos_setpoint_world[1] >  2.5) setpoint.pos_setpoint_world[1] =  2.5;
        }
     
    }
    /* Cửa sổ chỉ đóng khi bấm ESC. */
    /* --- telemetry + camera --- */
    cam_update();

    /* get framebuffer viewport */
    mjrRect viewport = {0, 0, 0, 0};
    glfwGetFramebufferSize(window, &viewport.width, &viewport.height);

    /* update scene and render */
    mjv_updateScene(m, d, &opt, NULL, &cam, mjCAT_ALL, &scn);
    mjr_render(viewport, &scn, &con);

    /* swap OpenGL buffers (blocking call due to v-sync) */
    glfwSwapBuffers(window);

    /* process pending GUI events, call GLFW callbacks */
    glfwPollEvents();
  }

  /* free visualization storage */
  mjv_freeScene(&scn);
  mjr_freeContext(&con);

  /* free MuJoCo model and data */
  Log_close();
  mj_deleteData(d);
  mj_deleteModel(m);

  /* terminate GLFW (crashes with Linux NVidia drivers) */
#if defined(__APPLE__) || defined(_WIN32)
  glfwTerminate();
#endif
  return 0;
}
