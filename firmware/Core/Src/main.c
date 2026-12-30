/* TODO: Add the STM32 application entry point and initialization sequence. */
/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "usb_device.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "MPU6050.h"
#include "usbd_cdc_if.h"
#include "GPS_NEO_M6.h"
#include "stm32_parser.h"
#include "arm_math.h"
#include <math.h>

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
#define Ki_phi   0.20f   // Replace with Ki_att_d(1,1) 0.35
#define Ki_theta 0.20f   // Replace with Ki_att_d(2,2) 0.38
#define I_MAX   13.0f    // Anti-windup limit
#define Ki_yaw     0.001f    // start small
#define I_MAX_YAW  0.7f    // yaw integrator limit
#define Kb_phi   0.6f    // tracking gain, start ~2-10x Ki_phi and tune from there
#define Kb_theta 0.6f
#define Kb_yaw   0.004f   // scale roughly with Ki_yaw the way Kb_phi scales with Ki_phi

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;
I2C_HandleTypeDef hi2c3;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;
TIM_HandleTypeDef htim5;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
DMA_HandleTypeDef hdma_usart1_rx;
DMA_HandleTypeDef hdma_usart2_rx;

/* USER CODE BEGIN PV */
static float throttle_cmd = 5.0f;       // current smoothed thrust command, starts at ground-idle value
#define THROTTLE_MIN    5.0f            // ground-idle / arm thrust
float THROTTLE_HOVER = 13.f;           // your actual tuned hover thrust -- pick ONE value, not two
#define THROTTLE_TAU    1.0f            // seconds: how fast throttle_cmd approaches target. Bigger = gentler climb-out
float damping_phi = 0.075f;   // viscosity coefficient
float damping_theta = 0.075f;
static float e_yaw_I = 0.0f;
#define MAX_PWM_DELTA  0.05f      // maximum allowed change per sample (0.5 % per 10 ms ? 50 % per second)
static float prev_motor_pwm[4] = {0.25f, 0.25f, 0.25f, 0.25f};
static uint8_t slew_init_done = 0;
volatile uint32_t loop_hz_counter = 0;
volatile uint32_t loop_hz_last    = 0;
uint32_t loop_hz_window_start     = 0;
static uint32_t last_printed_setpoint_tick = 0;
GPS_t gps;
MPU6050_t imu_primary;
MPU6050_t imu_secondary;

    MPU6050_Config cfg_primary = {
        .hi2c            = &hi2c1,
        .dev_address     = MPU6050_ADDR_AD0_LOW,
        .accel_scale     = MPU6050_ACCEL_8G,
        .gyro_scale      = MPU6050_GYRO_500DPS,
        .dlpf_filter     = MPU6050_DLPF_42HZ,   
        .sample_rate_div = 0,                    
        .i2c_timeout_ms  = 50                    
    };
 
    MPU6050_Config cfg_secondary = {
        .hi2c            = &hi2c3,
        .dev_address     = MPU6050_ADDR_AD0_HIGH, 
        .accel_scale     = MPU6050_ACCEL_8G,
        .gyro_scale      = MPU6050_GYRO_1000DPS,
        .dlpf_filter     = MPU6050_DLPF_42HZ,
        .sample_rate_div = 0,
        .i2c_timeout_ms  = 50
    };
    ///4.410 4.975 
    static uint8_t flight_rx_buf[32];
    float32_t K_rate[9] = {0.2834f * 1.25f  , 0 , 0 , 0 , 0.2685f * 1.25f  , 0 , 0 , 0 ,  0.033f} , K_angle[9] = {3.60f , 0.0f , 0.0f , 0.0f , 3.6f , 0.0f , 0.0f , 0.0f , 0.22f } , K_position[8] = {-0.0133 , -0.0742 , -0.0029 , -0.0072 , 0.0028 , 0.0071 , 0.0172 , 0.0887 } , 
    omega_ref[3]={0 , 0 , 0} , eta_ref[3] = {0 , 0 , 0} , pos_ref[6]= {0 , 0 , 0 , 0 , 0 , 0};
    arm_matrix_instance_f32 matK ; 
    volatile int time     = 0;
    volatile uint8_t ctrig    = 0;
    volatile uint8_t high_trig = 0;
    volatile float US_height = 0 , pre_US_height = 0 , phi1 = 0 , phi2 = 0 , theta1 = 0 , theta2 = 0 , psi1 = 0 , psi2 = 0 , DT=0.01, p_clean = 0 , q_clean = 0 ,r_clean = 0 , r_ref = 0 , p_ref = 0 , q_ref = 0 , phi_ref = 0 , theta_ref = 0 , psi_ref = 0 ; 
    volatile uint32_t us_start = 0 , us_end = 0 ;
    float dist;
    volatile uint8_t ctrl_ready = 0;
    #define RAD2DEG (180.0f / 3.14159265f)
    #define DEG2RAD (3.14159265f / 180.0f)
    volatile uint8_t us_new_reading = 0;
    volatile uint8_t tx_ready = 0;
    volatile uint8_t motor_kill = 0;
/* ===================== Attitude filter (roll/pitch) ===================== */
typedef struct {
    float angle;    /* state: fused angle (deg) */
    float bias1;    /* state: gyro1 bias (deg/s) */
    float bias2;    /* state: gyro2 bias (deg/s) */
    float P[3][3];
    float Q_angle;
    float Q_bias1;
    float Q_bias2;
    float R_accel;
} AttitudeKF_t;

AttitudeKF_t kf_roll, kf_pitch;

/* ===================== Generic 2-state filter (height, pos X, pos Y) ==== */
typedef struct {
    float pos;      /* state: position (m) -- height or horizontal */
    float vel;      /* state: velocity (m/s) */
    float P[2][2];
    float Q_pos;
    float Q_vel;
    float R_meas;
} PosKF_t;

PosKF_t kf_height, kf_pos_x, kf_pos_y;

uint32_t tick_count = 0;
volatile float body_phi = 0.0f, body_theta = 0.0f;
volatile float body_p_clean = 0.0f, body_q_clean = 0.0f;
volatile float body_r_clean=0.0f;
static uint8_t gps_origin_set = 0;
static float   gps_lat0 = 0.0f, gps_lon0 = 0.0f;
volatile float dbg_phi_acc1 = 0.0f, dbg_phi_acc2 = 0.0f;

    float o[3] = { 0 , 0 , 0 } , po[3] = { 0 , 0 , 0 } , et[3] = {0 , 0 , 0 } , U1data[3] , U2data[4] , motor_data[4],err_angle_data[3],err_rate_data[3]  ;
    arm_matrix_instance_f32 omega , postition , eta , U1 , U2 , motorcom , K_angle_mat , K_pos_mat, error_rate_mat , error_angle_mat , error_pos_mat, rate_ref, angle_ref ;
    float Z_dot_ref = 0 , Z_ref = 0.15 , X_ref = 0 ,X_dot_ref = 0 , Y_ref = 0 , Y_dot_ref = 0 ;
    static const float motor_slope[4] = {
    924.285714285715f,   // M1
    911.43137751303f,   // M2
    890.000000000000f,   // M3
    930.000000000001f    // M4
};

static const float motor_intercept[4] = {
    -169.190476190477f,  // M1
    -171.290552494416f,  // M2
    -163.666666666667f,  // M3
    -177.333333333334f   // M4
};
    volatile uint8_t use_yaw_in_position_rotation = 0;  /* disableable, see above -- default OFF */
volatile uint8_t gps_reference_established = 0;
volatile uint8_t g_armed = 0;
static float e_phi_I = 0.0f, e_theta_I = 0.0f;

#define ZUPT_GYRO_THRESH_DPS   3.0f
#define ZUPT_ACCEL_TOL_G       0.04f
#define ZUPT_R_VEL             0.0005f
float32_t mixer_data[16] = {
    0.25f,   -1.4142f,  -1.4142f,   96.0f,
    0.25f,   -1.4142f,   1.4142f,  -96.0f,
    0.25f,  1.4142f,   1.4142f,   96.0f,
    0.25f,  1.4142f,  -1.4142f,  -96.0f
};

volatile float raw_p = 0.0f, raw_q = 0.0f, raw_r = 0.0f;
volatile float raw_phi = 0.0f, raw_theta = 0.0f;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_I2C1_Init(void);
static void MX_I2C3_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM5_Init(void);
/* USER CODE BEGIN PFP */

void DWT_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
}

void delay_us(uint32_t us)
{
  uint32_t start = DWT->CYCCNT;
  uint32_t ticks = us * (SystemCoreClock / 1000000U);
  while((DWT->CYCCNT-start)<ticks)
  {
  
  }
}

void Ultrasonic_Trigger(void)
{
    high_trig=1;
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0 , GPIO_PIN_SET);
    delay_us(10U);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, GPIO_PIN_RESET);
}



///////////////////////////////////////////tests

/* --- tiny 3x3 helpers, used only by the attitude filter --- */
static void mat3_mult(const float A[3][3], const float B[3][3], float R[3][3])
{
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
        {
            float s = 0.0f;
            for (int k = 0; k < 3; k++) s += A[i][k] * B[k][j];
            R[i][j] = s;
        }
}
static void mat3_transpose(const float A[3][3], float R[3][3])
{
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) R[j][i] = A[i][j];
}

void AttitudeKF_Init(AttitudeKF_t *kf)
{
    kf->angle = 0.0f; kf->bias1 = 0.0f; kf->bias2 = 0.0f;
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) kf->P[i][j] = 0.0f;
    kf->P[0][0] = 1.0f; kf->P[1][1] = 1.0f; kf->P[2][2] = 1.0f;

    kf->Q_angle = 0.001f;
    kf->Q_bias1 = 0.003f;
    kf->Q_bias2 = 0.003f;
    kf->R_accel = 2.0f;
}

/* rate1/rate2: raw gyro readings (deg/s) for this axis, from IMU1/IMU2.
 * accel_angle: accelerometer-derived angle (deg) for this axis -- the only
 * thing that makes bias observable at all.
 * Returns the clean fused rate via *clean_rate_out; the clean angle is
 * simply kf->angle afterward. */
void AttitudeKF_Predict(AttitudeKF_t *kf, float rate1, float rate2, float dt, float *clean_rate_out)
{
    uint8_t r1_ok = isfinite(rate1);
    uint8_t r2_ok = isfinite(rate2);

    float combined_rate;
    if (r1_ok && r2_ok)      combined_rate = 0.5f * (rate1 - kf->bias1) + 0.5f * (rate2 - kf->bias2);
    else if (r1_ok)          combined_rate = rate1 - kf->bias1;   /* fall back to whichever gyro is alive */
    else if (r2_ok)          combined_rate = rate2 - kf->bias2;
    else                     combined_rate = 0.0f;                /* both dead this tick -- freeze angle */

    kf->angle += dt * combined_rate;

    float h = 0.5f * dt;
    float F[3][3]  = {{1.0f, -h, -h}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};
    float Ft[3][3]; mat3_transpose(F, Ft);
    float FP[3][3]; mat3_mult(F, kf->P, FP);
    float Pnew[3][3]; mat3_mult(FP, Ft, Pnew);
    Pnew[0][0] += kf->Q_angle*dt;
    Pnew[1][1] += kf->Q_bias1*dt;
    Pnew[2][2] += kf->Q_bias2*dt;
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) kf->P[i][j] = Pnew[i][j];

    if (clean_rate_out) *clean_rate_out = combined_rate;
}

void AttitudeKF_Correct(AttitudeKF_t *kf, float measured_angle, uint8_t wrap_180)
{
    if (!isfinite(measured_angle)) return;   /* reject bad measurement outright -- no update this tick */

    float y = measured_angle - kf->angle;
    if (wrap_180)
    {
        while (y >  180.0f) y -= 360.0f;
        while (y < -180.0f) y += 360.0f;
    }

    float S = kf->P[0][0] + kf->R_accel;
    float K0 = kf->P[0][0] / S;
    float K1 = kf->P[1][0] / S;
    float K2 = kf->P[2][0] / S;

    kf->angle += K0 * y;
    kf->bias1 += K1 * y;
    kf->bias2 += K2 * y;
    if (kf->angle > 180.0f) kf->angle -= 360.0f;
    if (kf->angle < -180.0f) kf->angle += 360.0f;

    float P00 = kf->P[0][0], P01 = kf->P[0][1], P02 = kf->P[0][2];
    kf->P[0][0] -= K0 * P00; kf->P[0][1] -= K0 * P01; kf->P[0][2] -= K0 * P02;
    kf->P[1][0] -= K1 * P00; kf->P[1][1] -= K1 * P01; kf->P[1][2] -= K1 * P02;
    kf->P[2][0] -= K2 * P00; kf->P[2][1] -= K2 * P01; kf->P[2][2] -= K2 * P02;
}

/* AttitudeKF_Update (roll/pitch) becomes a thin wrapper: */
void AttitudeKF_Update(AttitudeKF_t *kf, float rate1, float rate2, float accel_angle,
                       float dt, float *clean_rate_out)
{
    AttitudeKF_Predict(kf, rate1, rate2, dt, clean_rate_out);
    AttitudeKF_Correct(kf, accel_angle, 0);
}

void PosKF_Init(PosKF_t *kf, float q_pos, float q_vel, float r_meas)
{
    kf->pos = 0.0f; kf->vel = 0.0f;
    kf->P[0][0] = 1.0f; kf->P[0][1] = 0.0f; kf->P[1][0] = 0.0f; kf->P[1][1] = 1.0f;
    kf->Q_pos = q_pos; kf->Q_vel = q_vel; kf->R_meas = r_meas;
}

void PosKF_Predict(PosKF_t *kf, float accel_world, float dt)
{
    kf->pos += kf->vel * dt + 0.5f * accel_world * dt * dt;
    kf->vel += accel_world * dt;

    float p00 = kf->P[0][0], p01 = kf->P[0][1], p11 = kf->P[1][1];
    kf->P[0][0] = p00 + dt * 2.0f * p01 + dt * dt * p11 + kf->Q_pos*dt;
    kf->P[0][1] = p01 + dt * p11;
    kf->P[1][0] = kf->P[0][1];
    kf->P[1][1] = p11 + kf->Q_vel*dt;
}

void PosKF_Update(PosKF_t *kf, float measured_pos)
{
    float y = measured_pos - kf->pos;
    float S = kf->P[0][0] + kf->R_meas;
    float K0 = kf->P[0][0] / S;
    float K1 = kf->P[1][0] / S;

    kf->pos += K0 * y;
    kf->vel += K1 * y;

    float p00 = kf->P[0][0], p01 = kf->P[0][1];
    kf->P[0][0] = (1.0f - K0) * p00;
    kf->P[0][1] = (1.0f - K0) * p01;
    kf->P[1][0] = kf->P[1][0] - K1 * p00;
    kf->P[1][1] = kf->P[1][1] - K1 * p01;
}
/* Zero-velocity update: drive a PosKF's velocity state toward 0. Only call
 * this when you have independent evidence the vehicle is actually
 * stationary (gyro+accel quiescent AND disarmed) -- calling it while
 * genuinely moving will corrupt the estimate. H = [0 1]. */
void PosKF_UpdateZeroVel(PosKF_t *kf, float r_zupt)
{
    float y = 0.0f - kf->vel;
    float S = kf->P[1][1] + r_zupt;
    float K0 = kf->P[0][1] / S;
    float K1 = kf->P[1][1] / S;

    kf->pos += K0 * y;
    kf->vel += K1 * y;

    float p10 = kf->P[1][0], p11 = kf->P[1][1];
    kf->P[0][0] -= K0 * p10;
    kf->P[0][1] -= K0 * p11;
    kf->P[1][0] -= K1 * p10;
    kf->P[1][1] -= K1 * p11;
}

static uint8_t is_stationary(float p_dps, float q_dps, float r_dps, float accel_mag_g)
{
    float gyro_activity = fabsf(p_dps) + fabsf(q_dps) + fabsf(r_dps);
    return (gyro_activity < ZUPT_GYRO_THRESH_DPS) &&
           (fabsf(accel_mag_g - 1.0f) < ZUPT_ACCEL_TOL_G);
}

uint8_t PosKF_UpdateGated(PosKF_t *kf, float measured_pos, float gate_sigma)
{
    float y = measured_pos - kf->pos;
    float S = kf->P[0][0] + kf->R_meas;

    if (fabsf(y) > gate_sigma * sqrtf(S))
    {
        return 0U; /* implausible jump -- ignore this sample */
    }

    float K0 = kf->P[0][0] / S;
    float K1 = kf->P[1][0] / S;
    kf->pos += K0 * y;
    kf->vel += K1 * y;

    float p00 = kf->P[0][0], p01 = kf->P[0][1];
    kf->P[0][0] = (1.0f - K0) * p00;
    kf->P[0][1] = (1.0f - K0) * p01;
    kf->P[1][0] = kf->P[1][0] - K1 * p00;
    kf->P[1][1] = kf->P[1][1] - K1 * p01;
    return 1U;
}

/* Full body->world (ZYX Euler: yaw-pitch-roll) rotation of the raw
 * accelerometer specific-force vector, gravity removed in world frame.
 * This replaces the old cos*cos-only height correction and the completely
 * uncorrected x/y -- a 2 deg tilt was leaking ~0.34 m/s^2 into horizontal,
 * which is exactly the runaway you're seeing.
 *
 * use_yaw: 0 = roll+pitch only (safe default -- yaw drifts ~0.7 deg/s with
 * no GPS lock per your stationary log, and folding that into position
 * rotation would inject heading error into your GPS-referenced x/y).
 * 1 = full 3-axis rotation (more physically correct once yaw is trustworthy,
 * e.g. sustained GPS lock feeding regular course-over-ground corrections). */
static void body_accel_to_world(float ax_g, float ay_g, float az_g,
                                 float phi_deg, float theta_deg, float psi_deg,
                                 uint8_t use_yaw,
                                 float *ax_world, float *ay_world, float *az_world)
{
    float phi   = phi_deg   * DEG2RAD;
    float theta = theta_deg * DEG2RAD;
    float psi   = use_yaw ? (psi_deg * DEG2RAD) : 0.0f;

    float cphi = cosf(phi),   sphi = sinf(phi);
    float cth  = cosf(theta), sth  = sinf(theta);
    float cpsi = cosf(psi),   spsi = sinf(psi);

    /* R = Rz(psi) * Ry(theta) * Rx(phi), body -> world */
    float R00 = cth*cpsi;
    float R01 = sphi*sth*cpsi - cphi*spsi;
    float R02 = cphi*sth*cpsi + sphi*spsi;
    float R10 = cth*spsi;
    float R11 = sphi*sth*spsi + cphi*cpsi;
    float R12 = cphi*sth*spsi - sphi*cpsi;
    float R20 = -sth;
    float R21 = sphi*cth;
    float R22 = cphi*cth;

    float fx = (R00*ax_g + R01*ay_g + R02*az_g) * 9.81f;
    float fy = (R10*ax_g + R11*ay_g + R12*az_g) * 9.81f;
    float fz = (R20*ax_g + R21*ay_g + R22*az_g) * 9.81f;

    *ax_world = fx;
    *ay_world = fy;
    *az_world = fz - 9.81f;   /* remove gravity -- level+stationary => 0, matches your old convention */
}

/* Flat-earth GPS -> local meters, origin = first valid fix. Fine for a
 * small-scale drone flight; NOT valid over long distances. */
static void GPS_ToLocalXY(float lat, float lon, float *x, float *y)
{
    if (!gps_origin_set)
    {
        gps_lat0 = lat; gps_lon0 = lon;
        gps_origin_set = 1U;
    }
    float m_per_deg_lat = 111320.0f;
    float m_per_deg_lon = 111320.0f * cosf(gps_lat0 * DEG2RAD);
    *x = (lon - gps_lon0) * m_per_deg_lon;
    *y = (lat - gps_lat0) * m_per_deg_lat;
}
    AttitudeKF_t kf_yaw;
    volatile float body_psi = 0.0f;
    
    
    void rates_controller(arm_matrix_instance_f32 ref)
    {
      arm_mat_sub_f32(&ref, &omega , &error_rate_mat);
      arm_mat_mult_f32(&matK, &error_rate_mat, &U1);
    }
    
    
    void angle_controller(arm_matrix_instance_f32 ref)
    {
      arm_mat_sub_f32(&ref, &eta, &error_angle_mat);
  arm_mat_mult_f32(&K_angle_mat, &error_angle_mat, &rate_ref);

  float phi_err   = error_angle_mat.pData[0];  // rad
  float theta_err = error_angle_mat.pData[1];  // rad

  // ---- Roll: back-calculated anti-windup ----
  float P_phi = rate_ref.pData[0];              // proportional contribution only
  float v_phi = P_phi + e_phi_I;                 // unsaturated P+I (uses last cycle's I)
  float u_phi = fminf(fmaxf(v_phi, -I_MAX), I_MAX);
  rate_ref.pData[0] = u_phi;
  e_phi_I += Ki_phi * phi_err * DT + Kb_phi * (u_phi - v_phi) * DT;

  // ---- Pitch: same pattern ----
  float P_theta = rate_ref.pData[1];
  float v_theta = P_theta + e_theta_I;
  float u_theta = fminf(fmaxf(v_theta, -I_MAX), I_MAX);
  rate_ref.pData[1] = u_theta;
  e_theta_I += Ki_theta * theta_err * DT + Kb_theta * (u_theta - v_theta) * DT;

  // ---- Yaw ----
  float yaw_err = error_angle_mat.pData[2];
  while (yaw_err >  3.14159265f) yaw_err -= 2.0f * 3.14159265f;
  while (yaw_err < -3.14159265f) yaw_err += 2.0f * 3.14159265f;

  float P_yaw = rate_ref.pData[2];
  float v_yaw = P_yaw + e_yaw_I;
  float u_yaw = fminf(fmaxf(v_yaw, -I_MAX_YAW), I_MAX_YAW);
  rate_ref.pData[2] = u_yaw;
  e_yaw_I += Ki_yaw * yaw_err * DT + Kb_yaw * (u_yaw - v_yaw) * DT;
  rate_ref.pData[0] -= damping_phi * omega.pData[0];
  rate_ref.pData[1] -= damping_theta * omega.pData[1];
  rate_ref.pData[2] -= 0.005f * omega.pData[2];
  rates_controller(rate_ref);
      
    }
    
    
    
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_I2C1_Init();
  MX_I2C3_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USB_DEVICE_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM4_Init();
  MX_TIM5_Init();
  /* USER CODE BEGIN 2 */
  

  DWT_Init();
  HAL_TIM_IC_Start_IT(&htim2, TIM_CHANNEL_2);
  SCB->CPACR |= ((3UL << 10*2) | (3UL << 11*2));
  USB_OTG_FS->GCCFG |= USB_OTG_GCCFG_NOVBUSSENS; 
   HAL_Delay(1000);
  if (MPU6050_Init(&imu_primary, &cfg_primary) != MPU6050_OK)
    {
        Error_Handler();
    }
  
  if (MPU6050_Init(&imu_secondary, &cfg_secondary) != MPU6050_OK)
    {
        Error_Handler();
    }
  
  MPU6050_Calibrate(&imu_primary, 200, 1.0f);
  MPU6050_Calibrate(&imu_secondary, 200, 1.0f);
  
  for(int i=0;i<10;i++)
  {
    MPU6050_ReadAll(&imu_primary);
    MPU6050_ReadAll(&imu_secondary);
    HAL_Delay(20); 
  }
    HAL_Delay(2000);
    HAL_TIM_Base_Start_IT(&htim4);
    
    AttitudeKF_Init(&kf_yaw);
    kf_yaw.Q_angle = 0.01f;   /* higher than roll/pitch: no frequent absolute reference */
    kf_yaw.R_accel = 25.0f;
    arm_mat_init_f32(&matK, 3, 3, K_rate);
    float Az=-1.6937/2;
    float Az_dot=-2.95/2;
    AttitudeKF_Init(&kf_roll);
    AttitudeKF_Init(&kf_pitch);
    AttitudeKF_Init(&kf_yaw);
    kf_yaw.Q_angle = 0.01f;
    kf_yaw.R_accel = 25.0f;
    PosKF_Init(&kf_height, 0.0001f, 0.01f, 0.0005f);
    PosKF_Init(&kf_pos_x,  0.0001f, 0.01f, 9.0f);
    PosKF_Init(&kf_pos_y,  0.0001f, 0.01f, 9.0f);
    arm_mat_init_f32(&eta, 3, 1, et);
    arm_mat_init_f32(&omega, 3, 1, o);
    arm_mat_init_f32(&postition, 3, 1 , po); 
    arm_mat_init_f32(&U1, 3, 1, U1data);
    arm_mat_init_f32(&U2, 4, 1 , U2data); 
    arm_mat_init_f32(&motorcom, 4, 1, motor_data);
    arm_mat_init_f32(&K_angle_mat, 3, 3, K_angle);
    arm_mat_init_f32(&K_pos_mat, 2, 4, K_position);
    arm_mat_init_f32(&error_angle_mat, 3, 1, err_angle_data);
    arm_mat_init_f32(&error_rate_mat,  3, 1, err_rate_data);
    arm_mat_init_f32(&rate_ref,        3, 1, omega_ref);
    arm_mat_init_f32(&angle_ref,       3, 1, eta_ref);
    uint32_t loop_counter = 0;
    HAL_Delay(2000);
    GPS_Init(&gps, &huart2);
    GPS_EnableSBAS(&huart2);
    //static char report_buf[128];
    HAL_UARTEx_ReceiveToIdle_DMA(&huart1, flight_rx_buf, sizeof(flight_rx_buf));
    __HAL_DMA_DISABLE_IT(&hdma_usart1_rx, DMA_IT_HT);
    arm_matrix_instance_f32 mixer;
    arm_mat_init_f32(&mixer, 4, 4, mixer_data);
  
  uint32_t last_loop_tick = HAL_GetTick(); // Track loop frequency/period
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);
  
  //ESC calibration
  /*
  while(1)
  {
    if(!motor_kill)
    {
    TIM3->CCR1 = 2000;
    TIM3->CCR2 = 2000;
    TIM3->CCR3 = 2000;
    TIM3->CCR4 = 2000;
    HAL_Delay(100);
    }
    else
    {
    TIM3->CCR1 = 1000;
    TIM3->CCR2 = 1000;
    TIM3->CCR3 = 1000;
    TIM3->CCR4 = 1000;
    HAL_Delay(100);
    }
  
  }*/

  
    TIM3->CCR1 = 1000;
    TIM3->CCR2 = 1000;
    TIM3->CCR3 = 1000;
    TIM3->CCR4 = 1000;
    HAL_Delay(500);
    TIM3->CCR1 = 1300 ;
    TIM3->CCR2 = 1300 ;
    TIM3->CCR3 = 1300 ;
    TIM3->CCR4 = 1300 ;
    HAL_Delay(5000);
  static char txbuf[500];
  HAL_Delay(1);
  uint8_t startflight=0;
  int start_time = HAL_GetTick();
  
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  
  while (1)
  {
    
    
    STM32_Check_Frame_Timeout();
    CurrentSetpoints_t sp_snapshot;
    __disable_irq();
    sp_snapshot = *(CurrentSetpoints_t *)&CurrentSetpoints;
    __enable_irq();
    if(ctrl_ready){
      ctrl_ready = 0 ;
    
    postition.pData[0] = kf_pos_x.pos;
    postition.pData[1] = kf_pos_y.pos;
    postition.pData[2] = kf_height.pos;
    
    eta.pData[1] =  body_theta * DEG2RAD;
    eta.pData[0] =  body_phi * DEG2RAD;
    eta.pData[2] =  body_psi * DEG2RAD;
    
    omega.pData[0] = (body_p_clean) * DEG2RAD;
    omega.pData[1] = (body_q_clean) * DEG2RAD; 
    omega.pData[2] = (body_r_clean) * DEG2RAD;
    
    angle_ref.pData[0] = (float) sp_snapshot.axis1_sp/1000.f ;
    angle_ref.pData[1] = (float) sp_snapshot.axis2_sp/1000.f ;
    angle_ref.pData[2] = (float) 0*sp_snapshot.axis3_sp/1000.f ;
    
    
    angle_controller(angle_ref);
    /*for (int i = 0; i < 3; i++) {
    if (U1.pData[i] >  TORQUE_MAX) U1.pData[i] =  TORQUE_MAX;
    if (U1.pData[i] < -TORQUE_MAX) U1.pData[i] = -TORQUE_MAX;
    }*/
    float cos_phi   = cosf(body_phi * DEG2RAD);
    float cos_theta = cosf(body_theta * DEG2RAD);
    float tilt_compensation = 1.0f / (cos_phi * cos_theta + 0.05f);

    
    Z_ref = 0.11;
    volatile float z_cor =  -Az * (Z_ref - US_height/100.f) - Az_dot * (Z_dot_ref - kf_height.vel);
    float throttle_target = THROTTLE_HOVER + (float)sp_snapshot.aux_sp;  // hover +- 4
    throttle_cmd += (throttle_target - throttle_cmd) * (DT / THROTTLE_TAU);    z_cor=0 ;

    U2.pData[1] = U1.pData[0] ;
    U2.pData[2] = U1.pData[1] ;
    U2.pData[3] = U1.pData[2] ;
    U2.pData[0] = (z_cor + throttle_cmd) * tilt_compensation;
    
    
    arm_mat_mult_f32(&mixer, &U2, &motorcom);
    
    
    for (int i = 0; i < 4; i++)
  {
    // motorcom is in Newtons; convert to grams-force
    float thrust_g = motorcom.pData[i] * 102.0f;

    // thrust_g = slope * pwm + intercept
    // pwm = (thrust_g - intercept) / slope
    float pwm_norm = (thrust_g - motor_intercept[i]) / motor_slope[i];

    // Safety clamp
    if(i!=1){
      motorcom.pData[i] = fminf(fmaxf(pwm_norm, 0.25f), 0.85f);}
    else
    {
    motorcom.pData[i] = fminf(fmaxf(pwm_norm, 0.25f), 0.90f);
    }
  }
    
    // ---- Slew-rate limit (rate of change of PWM) ----
if (!slew_init_done)
{
    // First run: initialise previous values to current commanded PWM
    for (int i = 0; i < 4; i++)
        prev_motor_pwm[i] = motorcom.pData[i];
    slew_init_done = 1;
}
else
{
    for (int i = 0; i < 4; i++)
    {
        float desired = motorcom.pData[i];
        float delta = desired - prev_motor_pwm[i];
        // Clamp the change to the allowed range
        if (delta >  MAX_PWM_DELTA) delta =  MAX_PWM_DELTA;
        if (delta < -MAX_PWM_DELTA) delta = -MAX_PWM_DELTA;
        motorcom.pData[i] = prev_motor_pwm[i] + delta;
        prev_motor_pwm[i] = motorcom.pData[i];   // update for next cycle
    }
}
// Note: The final 0.45–0.85 clamp is already applied above;
// if you want the rate limiter to respect those bounds, keep it before the limiter.
// Here we apply the limiter after the clamp, so the output stays within [0.45,0.85] as well.
   /* if(sp_snapshot.aux_sp <= 0.05)
    {
      
    TIM3->CCR1 = 1500;
    TIM3->CCR2 = 1500;
    TIM3->CCR3 = 1500;
    TIM3->CCR4 = 1500;
    int stopsec=5;
    while(1)
    {
      if(stopsec > 0)
      {
    TIM3->CCR1 -= 100;
    TIM3->CCR2 -= 100;
    TIM3->CCR3 -= 100;
    TIM3->CCR4 -= 100;
    HAL_Delay(150);
      }
    }




    
    }*/
    if(sp_snapshot.armed==0)
    {
      motor_kill=1;
    }
    if (motor_kill)
    {
   //  motor_kill=1;
    motorcom.pData[0] = 0.0f;
    motorcom.pData[1] = 0.0f;
    motorcom.pData[2] = 0.0f;
    motorcom.pData[3] = 0.0f;
    }
    
    TIM3->CCR1 = (uint32_t)(motorcom.pData[2] * 1000.f ) + 1000   + 4 ; // +5
    TIM3->CCR2 = (uint32_t)(motorcom.pData[3] * 1000.f ) + 1000   + 4 ; //  +5
    TIM3->CCR3 = (uint32_t)(motorcom.pData[0] * 1000.f ) + 1000   - 10   ; // -30
    TIM3->CCR4 = (uint32_t)(motorcom.pData[1] * 1000.f ) + 1000   - 5 ; //-5
    }
    uint32_t current_tick = HAL_GetTick();
    
    if (tx_ready)
{
    int len = snprintf(txbuf, sizeof(txbuf),
    "t=%lu | pos(x=%.2f ,ax =%.2f, y=%.2f,az=%.2f,z=%.2f ,z_us=%.2f,az=%.2f ) | phi=%.1f th=%.1f psi=%.1f | "
    "p=%.1f q=%.1f r=%.1f | "
    "m1=%.2f m2=%.2f m3=%.2f m4=%.2f | gps(fix=%u,sat=%u) | "
    "rc(mode=%u armed=%u a1=%.2f a2=%.2f a3=%.2f aux=%.2f)\r\n",
    (unsigned long)current_tick,
    kf_pos_x.pos, imu_primary.ax , kf_pos_y.pos , imu_primary.ay , kf_height.pos, US_height,imu_primary.az,
    body_phi, body_theta, body_psi,
    body_p_clean, body_q_clean, body_r_clean,
    motorcom.pData[0], motorcom.pData[1], motorcom.pData[2], motorcom.pData[3],
    (unsigned)gps.fix_valid, (unsigned)gps.satellites,
    (unsigned)sp_snapshot.mode, (unsigned)sp_snapshot.armed,
    sp_snapshot.axis1_sp, sp_snapshot.axis2_sp, sp_snapshot.axis3_sp, sp_snapshot.aux_sp);

    if (CDC_Transmit_FS((uint8_t *)txbuf, (uint16_t)len) == USBD_OK)
    {
        tx_ready = 0;
        last_loop_tick = current_tick;
    }
}
    

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 400000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief I2C3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C3_Init(void)
{

  /* USER CODE BEGIN I2C3_Init 0 */

  /* USER CODE END I2C3_Init 0 */

  /* USER CODE BEGIN I2C3_Init 1 */

  /* USER CODE END I2C3_Init 1 */
  hi2c3.Instance = I2C3;
  hi2c3.Init.ClockSpeed = 400000;
  hi2c3.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c3.Init.OwnAddress1 = 0;
  hi2c3.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c3.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c3.Init.OwnAddress2 = 0;
  hi2c3.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c3.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C3_Init 2 */

  /* USER CODE END I2C3_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_IC_InitTypeDef sConfigIC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 83;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_BOTHEDGE;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 15;
  if (HAL_TIM_IC_ConfigChannel(&htim2, &sConfigIC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 83;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 9999;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 999;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 83;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 10000;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief TIM5 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM5_Init(void)
{

  /* USER CODE BEGIN TIM5_Init 0 */

  /* USER CODE END TIM5_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM5_Init 1 */

  /* USER CODE END TIM5_Init 1 */
  htim5.Instance = TIM5;
  htim5.Init.Prescaler = 83;
  htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim5.Init.Period = 50000;
  htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim5) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim5, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim5, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM5_Init 2 */

  /* USER CODE END TIM5_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 9600;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Stream5_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);
  /* DMA2_Stream2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream2_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
/* USER CODE BEGIN MX_GPIO_Init_1 */
/* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pin : PA0 */
  GPIO_InitStruct.Pin = GPIO_PIN_0;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart == &huart2)
    {
        GPS_UART_RxEventCallback(&gps, huart, Size);
    }
    else if (huart == &huart1)
    {
        for (uint16_t i = 0; i < Size; i++)
        {
            STM32_Parse_UART_Byte(flight_rx_buf[i]);
        }
        /* Re-arm for the next frame */

        HAL_UARTEx_ReceiveToIdle_DMA(&huart1, flight_rx_buf, sizeof(flight_rx_buf));
        __HAL_DMA_DISABLE_IT(&hdma_usart1_rx, DMA_IT_HT);
    }
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
    if (htim == &htim2)
    {
        if (high_trig)
        {
            /* Rising edge: remember it, then wait for the falling edge */
            high_trig = 0;
            us_start = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_2);
        }
        else
        {
            /* Falling edge: pulse is complete -- compute and correct */
            high_trig = 1;
            us_end = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_2);

            float raw_m  = ((float)(us_end - us_start) / 58.0f) / 100.0f;
            float raw_cm = raw_m * 100.0f;

            if (raw_cm > 2.0f && raw_cm <= 300.0f)
            {
                float tilt_m = raw_m * cosf(body_phi * DEG2RAD) * cosf(body_theta * DEG2RAD);
                PosKF_UpdateGated(&kf_height, tilt_m , 5);
                US_height = raw_cm;
            }
        }
    }
}
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim == &htim4)
    {
        MPU6050_ReadAll(&imu_primary);
        MPU6050_ReadAll(&imu_secondary);

        /* Same 90-degree remap you already had for IMU2's mounting --
         * VERIFY this physically matches your actual orientation; get
         * this wrong and phi/theta will be swapped or sign-flipped. */
        float gx2m = -imu_secondary.gy, gy2m = -imu_secondary.gx;
        float ax2m = -imu_secondary.ay, ay2m = -imu_secondary.ax, az2m = imu_secondary.az;
        
        float phi_acc1   = atan2f(imu_primary.ay, imu_primary.az) * RAD2DEG;
        float theta_acc1 = atan2f(-imu_primary.ax, sqrtf(imu_primary.ay*imu_primary.ay + imu_primary.az*imu_primary.az)) * RAD2DEG;
          
        float phi_acc2   = atan2f(ay2m, az2m) * RAD2DEG;
        float theta_acc2 = atan2f(-ax2m, sqrtf(ay2m*ay2m + az2m*az2m)) * RAD2DEG;
        dbg_phi_acc1 = phi_acc1;
        dbg_phi_acc2 = phi_acc2;
        float phi_accel   = atan2f(imu_primary.ay, imu_primary.az) * RAD2DEG;
        float theta_accel = atan2f(-imu_primary.ax, sqrtf(imu_primary.ay*imu_primary.ay + imu_primary.az*imu_primary.az)) * RAD2DEG;

        float p_clean, q_clean;
        AttitudeKF_Update(&kf_roll,  imu_primary.gx, gx2m, phi_accel,   0.01f, &p_clean);
        AttitudeKF_Update(&kf_pitch, imu_primary.gy, gy2m, theta_accel, 0.01f, &q_clean);
        float gz2m = -imu_secondary.gz;

        float r_clean;
        AttitudeKF_Predict(&kf_yaw, imu_primary.gz, gz2m, 0.01f, &r_clean);

        #define GPS_COG_MIN_SPEED_KMH  3.6f   /* below this, course-over-ground is noise */
        if (gps.fix_valid && gps.speed_kmh > GPS_COG_MIN_SPEED_KMH)
          {
            static uint32_t last_gps_time_yaw = 0;
          if (gps.utc_time != last_gps_time_yaw)
            {
              last_gps_time_yaw = gps.utc_time;
              AttitudeKF_Correct(&kf_yaw, gps.course_deg, 1);   /* wrap = 1 for yaw */
            }
          }

        body_psi = kf_yaw.angle;
        body_p_clean = p_clean;   body_q_clean = q_clean; body_r_clean = r_clean ;
        body_phi     = kf_roll.angle;
        body_theta   = kf_pitch.angle;

       /* --- Full body->world rotation, gravity properly removed --- */
        float ax_world, ay_world, az_world;
        body_accel_to_world(imu_primary.ax, imu_primary.ay, imu_primary.az,
                             body_phi, body_theta, body_psi,
                             use_yaw_in_position_rotation,
                             &ax_world, &ay_world, &az_world);

        float accel_mag_g = sqrtf(imu_primary.ax*imu_primary.ax +
                                   imu_primary.ay*imu_primary.ay +
                                   imu_primary.az*imu_primary.az);
        uint8_t stationary = is_stationary(body_p_clean, body_q_clean, body_r_clean, accel_mag_g)
                              && !g_armed;

        /* --- Height: predict every tick, correct from ultrasonic + ZUPT --- */
        PosKF_Predict(&kf_height, az_world, 0.01f);
        if (stationary) PosKF_UpdateZeroVel(&kf_height, ZUPT_R_VEL);

        tick_count++;
        if ((tick_count % 6U) == 0U)
        {
            Ultrasonic_Trigger();
        }

        /* --- Horizontal position: don't integrate at all until we have a
         * GPS reference to anchor to. No more free-running dead reckoning
         * with nothing to correct it. --- */
        if (gps_reference_established)
        {
            PosKF_Predict(&kf_pos_x, ax_world, 0.01f);
            PosKF_Predict(&kf_pos_y, ay_world, 0.01f);
            if (stationary)
            {
                PosKF_UpdateZeroVel(&kf_pos_x, ZUPT_R_VEL);
                PosKF_UpdateZeroVel(&kf_pos_y, ZUPT_R_VEL);
            }
        }

        if (gps.fix_valid && gps.satellites>=5 )
        {
        static uint32_t last_gps_time = 0;
        if (gps.utc_time != last_gps_time) 
        {
          last_gps_time = gps.utc_time;

           if (!gps_reference_established) 
           {
            if (1) 
            {
                float gx, gy;
                GPS_ToLocalXY(gps.latitude, gps.longitude, &gx, &gy); /* origin now latches on a SETTLED fix */
                kf_pos_x.pos = gx; kf_pos_x.vel = 0.0f;
                kf_pos_y.pos = gy; kf_pos_y.vel = 0.0f;
                gps_reference_established = 1U;
            }
          }
           else 
           {
            float gx, gy;
            GPS_ToLocalXY(gps.latitude, gps.longitude, &gx, &gy);
            PosKF_UpdateGated(&kf_pos_x, gx, 4.0f);
            PosKF_UpdateGated(&kf_pos_y, gy, 4.0f);
           }
        }
       }
       
        ctrl_ready = 1;   
        if ((tick_count % 3U) == 0U)   /* 100Hz / 5 = 20Hz */
          {
              tx_ready = 1;
          }
    }
}



/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
